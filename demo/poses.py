"""Pose controls for the single simulated tabletop scene (Isaac Lab process only)."""
import math

import torch

from isaacsimenvs.tasks.g1d_grasp.utils import dom, reward_utils, single_training
from isaacsimenvs.tasks.g1d_grasp.utils.goal_sequence import quat_mul, rotation_quat, rotation_vector
from isaacsimenvs.tasks.g1d_grasp.utils.kinematics import angle_between, inverse
from isaacsimenvs.tasks.g1d_grasp.utils.object_mix import oriented_bounds, target_clearance_sizes


def adjusted_pose(position, quaternion, axis, direction, tabletop):
    position = position.clone()
    if axis in ("x", "y", "z"):
        position[:, ("x", "y", "z").index(axis)] += direction * .03
        return position, quaternion.clone()
    # A quarter turn about a box edge leaves a stable face on the table.
    # Yaw is always around the tabletop normal, including after turning the box over.
    degrees = 90 if tabletop and axis in ("roll", "pitch") else 15
    vector = torch.zeros_like(position)
    vector[:, ("roll", "pitch", "yaw").index(axis)] = math.radians(direction * degrees)
    delta = rotation_quat(vector)
    rotated = quat_mul(delta, quaternion) if axis == "yaw" else quat_mul(quaternion, delta)
    return position, torch.nn.functional.normalize(rotated, dim=-1)


class PoseControls:
    def __init__(self, env):
        self.env = env
        self.ids = torch.arange(env.num_envs, device=env.device)
        self.seq = env._sequence
        self.surface = env.cfg.assets.conveyor_surface_z

    def object_pose(self):
        env = self.env
        return env.object.data.root_pos_w - env.scene.env_origins, env.object.data.root_quat_w

    def place_object(self, axis=None, direction=None):
        env, ids = self.env, self.ids
        position, quat = self.object_pose()
        stage = int(self.seq.level[0])
        spawn = env.cfg.single_training
        limits = position.new_tensor([spawn.static_box_forward_ranges_m[stage],
                                      spawn.static_box_lateral_ranges_m[stage]])
        if axis is None:
            position = position.clone()
            # Random XY and yaw on the current resting face.
            turn = torch.zeros_like(position)
            turn[:, 2].uniform_(-math.pi, math.pi)
            quat = quat_mul(rotation_quat(turn), quat)
        else:
            position, quat = adjusted_pose(position, quat, axis, direction, tabletop=True)

        low, high = oriented_bounds(quat, env._object_geometry_low_per_env, env._object_geometry_high_per_env)
        center = torch.stack((dom.belt_center_x(env, ids), env.conveyor.data.default_root_state[:, 1]), dim=1)
        half = torch.stack((dom.belt_half_width(env, ids),
                            torch.full_like(center[:, 1], env.cfg.assets.conveyor_belt_body_size[0] * .5)), dim=1)
        margin = env.cfg.assets.object_spawn_edge_margin
        minimum = torch.maximum(limits[:, 0], center - half - low[:, :2] + margin)
        maximum = torch.minimum(limits[:, 1], center + half - high[:, :2] - margin)
        if (maximum < minimum).any():
            return False
        if axis is None:
            position[:, :2] = minimum + torch.rand_like(minimum) * (maximum - minimum)
        elif ((position[:, :2] < minimum - 1e-5) | (position[:, :2] > maximum + 1e-5)).any():
            return False
        position[:, 2] = self.surface - low[:, 2] + env.cfg.assets.object_spawn_clearance
        self.show_placement(position, quat)
        return True

    def show_placement(self, position, quat):
        env = self.env
        env.object.write_root_pose_to_sim(torch.cat((position + env.scene.env_origins, quat), dim=1))
        env.object.write_root_velocity_to_sim(position.new_zeros((len(position), 6)))
        env.sim.forward()

    def start_grasp(self, player, position, quaternion):
        # Insert the preview pose into the ordinary reset BEFORE the robot/box
        # collision check, perception reset references and pickup goal are built.
        # Only this explicit reset uses it. Later automatic resets sample normally.
        finalize = single_training.finalize_box_launch

        def use_preview(env, ids, state):
            finalize(env, ids, state)
            state[:, :3] = position[ids]
            state[:, 3:7] = quaternion[ids]
            state[:, 7:13] = 0.

        single_training.finalize_box_launch = use_preview
        try:
            return player.env_reset(player.env)
        finally:
            single_training.finalize_box_launch = finalize

    def move_goal(self, axis=None, direction=None):
        env, seq, ids = self.env, self.seq, self.ids
        sizes = target_clearance_sizes(env, ids)
        if axis is None:
            # next() advances age/index even on rejection. Keep the previous
            # goal's counters and success state in that case.
            age, index = seq.target_age.clone(), seq.index.clone()
            position, quat = seq.next(ids, env._object_pos_w, sizes, self.surface)
            if seq.failed_sample.any():
                seq.target_age.copy_(age)
                seq.index.copy_(index)
                seq.failed_sample.zero_()
                seq.active.fill_(True)
                return False
        else:
            position, quat = adjusted_pose(env._target_object_pos_w, env._target_object_quat_w,
                                           axis, direction, tabletop=False)
            if not seq.valid_poses(ids, position, quat, sizes, self.surface).all():
                return False
            # Check the requested Cartesian pose against the measured grasp and
            # the training task's joint limits, table geometry and collision path.
            joints, offset, relative = seq._grasp(ids)
            lower, upper = seq.joint_bounds(ids)
            witness, p, q = seq._solve_proposal(position, quat, joints, lower, upper,
                seq.root_position, seq.root_quaternion, offset, relative, seq.pose_cfg.ik_iterations)
            if ((p - position).norm(dim=-1) > .006).any() or (angle_between(q, quat) > math.radians(3)).any():
                return False
            if not seq.path_valid(ids, joints, witness, offset, relative, sizes, self.surface).all():
                return False
            seq.goal_joint_witness[ids] = witness
            seq.goal_grasp_offset[ids] = offset
            seq.goal_grasp_quaternion[ids] = relative
            seq.return_joint_witness[ids] = joints
            seq.return_valid[ids] = True
            seq.destination_valid[ids] = False
            seq.sampling_return[ids] = False
            seq.rotation_only[ids] = axis in ("roll", "pitch", "yaw")
            seq.offset[ids] = position - seq.anchor[ids]
            seq.relative_quat[ids] = quat_mul(inverse(seq.base_quat[ids]), quat)
            seq.index[ids] += 1
            seq.target_age[ids] = 0
            seq._record_issued(ids)

        env._goal_round_index[ids] += 1
        env._target_object_pos_w[ids] = position
        env._target_object_quat_w[ids] = quat
        env._target_position_random_offset_w[ids] = seq.offset[ids]
        env._target_rotation_random_offset_rpy_deg[ids] = torch.rad2deg(rotation_vector(seq.relative_quat[ids]))
        env._goal_hold_steps[ids] = 0
        env._goal_best_hold_steps[ids] = 0
        env._goal_hold_progressed[ids] = False
        env._goal_within_tolerance[ids] = False
        env._target_bbox_reached[ids] = False
        env._closest_keypoint_max_dist[ids] = -1
        env._closest_tracking_dist[ids] = -1
        reward_utils.seed_pose_progress(env, ids, env._object_pos_w, env._tracking_quat_w, position, quat)
        return True
