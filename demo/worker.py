"""Three-finger G1-D policy demo; run inside the existing Isaac Lab environment.

HTTP threads only exchange immutable snapshots and queued commands. All Torch,
USD, PhysX, rendering and policy operations stay on the simulation main thread.
"""
from __future__ import annotations

import argparse
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
import os
from pathlib import Path
from queue import Empty, Full, Queue
import sys
import signal
from threading import Lock, Thread
import time
import traceback


def parse_command(payload):
    command = payload["command"]
    if command in ("next", "reset", "pause", "setup", "start", "randomize_object", "axes"):
        return command
    if command == "adjust":
        subject, axis, direction = payload["subject"], payload["axis"], payload["direction"]
        if (subject in ("object", "goal") and axis in ("x", "y", "z", "roll", "pitch", "yaw")
                and (subject != "object" or axis != "z") and type(direction) is int and direction in (-1, 1)):
            return (subject, axis, direction)
    raise ValueError("Invalid pose command")


class Exchange:
    def __init__(self):
        self.lock = Lock()
        self.commands = Queue(maxsize=16)
        self.state = {"phase": "starting", "message": "Loading simulator and policy"}
        self.jpeg = b""

    def publish(self, state, jpeg):
        with self.lock:
            self.state, self.jpeg = state, jpeg


class APIHandler(BaseHTTPRequestHandler):
    def __init__(self, *args, exchange, **kwargs):
        self.exchange = exchange
        super().__init__(*args, **kwargs)

    def reply(self, code, body, kind="application/json"):
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        with self.exchange.lock:
            state, jpeg = self.exchange.state, self.exchange.jpeg
        if self.path == "/api/state":
            self.reply(200, json.dumps(state, allow_nan=False).encode())
        elif self.path == "/api/frame":
            self.reply(200 if jpeg else 503, jpeg, "image/jpeg")
        else:
            self.reply(404, b'{}')

    def do_POST(self):
        if self.path != "/api/command":
            self.reply(404, b'{}')
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 1024:
                raise ValueError("Invalid request size")
            command = parse_command(json.loads(self.rfile.read(size)))
            self.exchange.commands.put_nowait(command)
        except (ValueError, KeyError, TypeError):
            self.reply(400, b'{"error":"Invalid command"}')
            return
        except Full:
            self.reply(429, b'{"error":"Command queue full"}')
            return
        self.reply(202, b'{"queued":true}')

    def log_message(self, *_):
        pass


def run(args, app, exchange):
    import gymnasium as gym
    import numpy as np
    from PIL import Image
    import torch
    import isaacsimenvs  # noqa: F401
    from isaacsimenvs.utils.hydra_utils import load_task_configs_with_hydra
    from copy import deepcopy
    from isaacsimenvs.tasks.g1d_grasp.utils.playback import configure_playback
    from isaacsimenvs.utils.rlgames_utils import register_rlgames_env
    from isaacsimenvs.tasks.g1d_grasp.utils import dom, reward_utils
    from isaacsimenvs.tasks.g1d_grasp.utils.goal_sequence import rotate
    from isaacsimenvs.tasks.g1d_grasp.utils.kinematics import angle_between
    from isaacsimenvs.tasks.g1d_grasp.utils.initial_pose import ResetPoseRejected
    from isaaclab.sim import PreviewSurfaceCfg, bind_visual_material
    from poses import PoseControls
    from isaacsimenvs.tasks.g1d_grasp.utils.brainco_physics import configure_simulation
    from rl_games.torch_runner import Runner, _load_checkpoint_weights, _infer_mixed_expl_num_groups
    from pxr import UsdGeom, Gf

    weights = _load_checkpoint_weights(None, str(args.checkpoint))
    state = weights.get("env_state") or {}
    if args.stage is None:
        args.stage = int((state.get("dynamimic_curriculum") or {}).get("stage", 0))
    robot_joint = state.get("robot_joint") or state.get("single_task", {}).get("robot_joint", {})
    if robot_joint.get("hand_type", "dex3") != "dex3" or "bimanual" in state:
        raise ValueError("This demo requires the single-hand Dex3 checkpoint")
    cfg, agent, _ = load_task_configs_with_hydra(
        "Dynamimic-G1DGrasp-Direct-v0", "rl_games_sapg_cfg_entry_point",
        ["env.scene.num_envs=1", "env.scene.clone_in_fabric=false",
         "hydra.run.dir=/tmp/dynahom-interactive-config"])
    cfg.goal_sequence.evaluation_stage = args.stage
    # The demo uses a generated box only. Mesh-catalog integrity checks require
    # the full training dataset, which is not needed for this scene. Restore
    # all remaining metadata, then supply our explicit procedural catalog.
    playback_state = deepcopy(state)
    playback_state["single_task"]["object_mix"]["enabled"] = False
    configure_playback(cfg, playback_state)
    cfg.object_mix.enabled = True
    saved_space = state.get("policy_space", state.get("single_policy_space"))
    if saved_space is None:
        raise ValueError("Checkpoint is missing its policy action-space metadata")
    agent["params"]["network"]["space"]["continuous"] = deepcopy(saved_space)
    configure_simulation(cfg)
    cfg.goal_sequence.curriculum_enabled = False
    cfg.goal_sequence.initial_stage = args.stage
    cfg.goal_sequence.statistics_env_start = 0
    cfg.scene.num_envs = 1
    cfg.object_generation.num_shape_buckets = 2
    cfg.training.sapg_expl_coef_block_size = 2
    stage_count = len(cfg.goal_sequence.stages)
    cfg.single_training.static_stage_probabilities = (1.,) * stage_count
    # The base and the independently randomized torso both affect the front
    # view at reset. The policy keeps the full action range when it starts.
    cfg.single_pose.root_xy_half_range_m = ((0., 0.),) * stage_count
    cfg.single_pose.root_yaw_half_range_deg = (0.,) * stage_count
    cfg.initial_pose.torso_ranges_deg = ((-1., 1.),) * stage_count
    cfg.initial_pose.joint_ranges_deg["torso_Joint"] = cfg.initial_pose.torso_ranges_deg
    cfg.single_training.preparation_spawn_enabled = False
    cfg.dom.preparation_spawn_enabled = False
    cfg.debug.enable_keyboard_reset = False
    cfg.debug.visualize_bbox_frames = False
    cfg.debug.visualize_bbox_keypoints = False
    cfg.debug.visualize_task_frames = False
    cfg.viewer.resolution = (args.width, args.height)
    cfg.viewer.eye = (1.65, 0., 1.48)
    cfg.viewer.lookat = (.08, 0., 1.15)
    cfg.viewer.origin_type = "world"
    # Keep the saved observation/controller contracts and DOM history; select
    # only procedural boxes for this first tabletop demonstration.
    def box_catalog(env, sizes, levels):
        sizes[:] = sizes.new_tensor([.12, .055, .06])
        reset = torch.zeros((len(sizes), 4))
        reset[:, 0] = 1
        return dict(entries=[], sha256="interactive-procedural-box",
            mesh_ids=torch.full((len(sizes),), -1, dtype=torch.long),
            low=-sizes.clone() * .5, high=sizes.clone() * .5, reset_quat=reset)

    dom.build_catalog = box_catalog
    # Capture still issues the first carry target. Subsequent targets are manual.
    reward_utils.goal_round_progression = lambda env, reached: torch.zeros_like(reached)
    cfg.episode_length_s = 1e10
    cfg.single_pose.front_goal_timeout_s = (3600.,) * len(cfg.goal_sequence.stages)
    for stage in cfg.goal_sequence.stages:
        stage.update(rounds=1000000, follow_timeout_s=3600., episode_timeout_s=1e10)
    agent["params"]["config"].update(num_actors=1, device="cuda:0", device_name="cuda:0")
    env = gym.make("Dynamimic-G1DGrasp-Direct-v0", cfg=cfg, render_mode="rgb_array")
    base = env.unwrapped
    try:
        clip = agent["params"]["env"]
        wrapped = register_rlgames_env(env, clip_obs=float(clip["clip_observations"]),
            clip_actions=float(clip["clip_actions"]),
            policy_space=agent["params"]["network"]["space"]["continuous"])
        runner = Runner()
        runner.load(agent)
        groups = _infer_mixed_expl_num_groups(weights)
        if groups is not None:
            runner.params["config"]["mixed_expl_num_groups"] = groups
        player = runner.create_player()
        # Load policy and its normalizer, leaving the demonstration-only scene
        # settings intact instead of restoring training rollout/environment state.
        player.set_weights(weights)
        with torch.inference_mode():
            obs = player.env_reset(player.env)
        player.get_batch_size(obs, 1)
        player.init_rnn()
        print(f"[Demo] Loaded checkpoint: {args.checkpoint}; observation shape: {tuple(obs.shape)}", flush=True)
        material_path = "/World/InteractiveBoxMaterial"
        material = PreviewSurfaceCfg(diffuse_color=(.65, .19, .045), roughness=.75)
        material.func(material_path, material)
        bind_visual_material("/World/envs/env_0/Object", material_path)
        # USD curves render in offscreen images; viewport debug lines do not.
        lines = UsdGeom.BasisCurves.Define(base.sim.stage, "/World/InteractiveTargetBBox")
        lines.CreateTypeAttr("linear")
        lines.CreateWrapAttr("nonperiodic")
        lines.CreateCurveVertexCountsAttr([2] * 12)
        lines.CreateWidthsAttr([.005])
        lines.SetWidthsInterpolation("constant")
        lines.CreateDisplayColorAttr([Gf.Vec3f(.1, .9, .35)])
        edges = torch.tensor([0, 1, 0, 2, 0, 4, 1, 3, 1, 5, 2, 3, 2, 6,
                              3, 7, 4, 5, 4, 6, 5, 7, 6, 7], device=base.device)
        poses = PoseControls(base)
        axes = []
        for name in ("Object", "Target"):
            curves = UsdGeom.BasisCurves.Define(base.sim.stage, f"/World/Interactive{name}Axes")
            curves.CreateTypeAttr("linear")
            curves.CreateCurveVertexCountsAttr([2, 2, 2])
            curves.CreatePointsAttr([Gf.Vec3f(0.)] * 6)
            curves.CreateWidthsAttr([.006])
            curves.SetWidthsInterpolation("constant")
            colors = curves.CreateDisplayColorPrimvar(UsdGeom.Tokens.uniform)
            colors.Set([Gf.Vec3f(.96, .09, .08), Gf.Vec3f(.1, .85, .2), Gf.Vec3f(.12, .42, 1.)])
            curves.MakeInvisible()
            axes.append(curves)
        basis = torch.eye(3, device=base.device) * .115
        editing, paused, show_axes = False, False, False
        selected_placement = None
        goal_number, reset_count, steps = 0, 0, 0
        pickup_message = "The policy is reaching for the box."
        setup_message = "Position the box on the table, then start the grasp."
        message = pickup_message

        def update_guides(object_p, object_q):
            goal_p, goal_q = base._target_object_pos_w, base._target_object_quat_w
            if editing:
                lines.MakeInvisible()
            else:
                corners = base._sequence.geometry_vertices(poses.ids, goal_p, goal_q, base._object_bbox_full_size_per_env)
                corners += base.scene.env_origins[:, None]
                lines.GetPointsAttr().Set(corners[:, edges].reshape(-1, 3).cpu().numpy())
                lines.MakeVisible()
            for i, (p, q) in enumerate(((object_p, object_q), (goal_p, goal_q))):
                if not show_axes or (editing and i == 1):
                    axes[i].MakeInvisible()
                    continue
                center = (p + base.scene.env_origins).expand(3, -1)
                tips = center + rotate(q.expand(3, -1), basis)
                axes[i].GetPointsAttr().Set(torch.stack((center, tips), dim=1).reshape(6, 3).cpu().numpy())
                axes[i].MakeVisible()

        with torch.inference_mode():
            update_guides(*poses.object_pose())
            for _ in range(8):
                base.render()
        last_frame = 0.
        redraw_until = 0.
        next_step = time.monotonic()
        with torch.inference_mode():
            while app.is_running() and (not args.steps or steps < args.steps):
                try:
                    command = exchange.commands.get_nowait()
                except Empty:
                    command = None
                if command == "axes":
                    show_axes = not show_axes
                elif command == "pause" and not editing:
                    paused = not paused
                elif command in ("reset", "setup"):
                    obs = player.env_reset(player.env)
                    player.init_rnn()
                    selected_placement = None
                    goal_number = 0
                    reset_count += 1
                    if command == "setup":
                        editing, paused = True, False
                    message = setup_message if editing else pickup_message
                elif command == "start" and editing:
                    selected_placement = tuple(value.clone() for value in poses.object_pose())
                    try:
                        obs = poses.start_grasp(player, *selected_placement)
                        editing = False
                        message = pickup_message
                    except ResetPoseRejected:
                        obs = player.env_reset(player.env)
                        poses.show_placement(*selected_placement)
                        message = "No clear starting arm pose. Adjust the box or retry."
                    player.init_rnn()
                elif command == "randomize_object" or (isinstance(command, tuple) and command[0] == "object"):
                    if editing:
                        params = () if command == "randomize_object" else command[1:]
                        message = (setup_message if poses.place_object(*params)
                                   else "Tabletop placement limit. Try the opposite direction.")
                elif command == "next" or (isinstance(command, tuple) and command[0] == "goal"):
                    if editing or not (base._pickup_tracking_active[0] and base._currently_holding[0]):
                        message = setup_message if editing else "Wait for a stable grasp and lift."
                    else:
                        params = () if command == "next" else command[1:]
                        if poses.move_goal(*params):
                            goal_number += 1
                            message = "New random target." if command == "next" else "Target pose updated."
                            # build_observations refreshes the tracking values before the next action.
                            obs = player.obs_to_torch(wrapped._process_obs(base._get_observations()))
                            if player.intr_reward_coef_embd is not None:
                                obs = torch.cat((obs, player.intr_reward_coef_embd), dim=1)
                        else:
                            message = "Current target retained. Try another direction or a random target."
                if not (paused or editing):
                    obs, _, done, _ = player.env_step(player.env, player.get_action(obs, is_deterministic=True))
                    steps += 1
                    if bool(done[0]):
                        player.init_rnn()
                        reset_count += 1
                        goal_number = 0
                        if selected_placement is None:
                            message = pickup_message
                        else:
                            # The env already reset its arm and episode buffers.
                            # Restore the user's placement for another attempt.
                            poses.show_placement(*selected_placement)
                            editing = True
                            message = "Grasp ended. Your tabletop pose is ready to adjust or retry."
                            redraw_until = time.monotonic() + 2.
                now = time.monotonic()
                if command is not None:
                    # Let the offscreen renderer settle after a stationary edit,
                    # then keep serving the cached image until the next input.
                    redraw_until = now + 2.
                redraw = not (editing or paused) or now < redraw_until
                if command is not None or (redraw and now - last_frame >= 1 / args.fps):
                    object_p, object_q = poses.object_pose()
                    update_guides(object_p, object_q)
                    rgb = base.render()
                    if rgb is None or rgb.shape != (args.height, args.width, 3):
                        raise RuntimeError(f"Invalid rendered image: {getattr(rgb, 'shape', None)}")
                    buffer = BytesIO()
                    Image.fromarray(np.asarray(rgb)).save(buffer, format="JPEG", quality=85)
                    active = bool(base._pickup_tracking_active[0])
                    reached = bool(base._target_bbox_reached[0])
                    holding = not editing and bool(base.episode_length_buf[0]) and bool(base._currently_holding[0])
                    if active and message == pickup_message:
                        message = "Choose a random target or adjust the green box."
                    if editing:
                        phase = "setup"
                    elif paused:
                        phase = "paused"
                    elif active:
                        phase = "reached" if reached else "tracking"
                    else:
                        phase = "grasping"
                    snapshot = dict(phase=phase, message=message, ready=True, holding=holding,
                        can_next=active and holding, editing=editing, axes_visible=show_axes,
                        goal_number=goal_number, reset_count=reset_count, steps=steps,
                        object_position=object_p[0].tolist(), object_quaternion_wxyz=object_q[0].tolist(),
                        goal_position=None if editing else base._target_object_pos_w[0].tolist(),
                        goal_quaternion_wxyz=None if editing else base._target_object_quat_w[0].tolist(),
                        bbox_size=base._object_bbox_full_size_per_env[0].tolist(),
                        position_error_m=None if editing else float((object_p-base._target_object_pos_w).norm()),
                        angle_error_deg=None if editing else float(torch.rad2deg(angle_between(object_q, base._target_object_quat_w))[0]),
                        lift_m=0. if editing else float(base._object_lift[0]), stage=args.stage)
                    exchange.publish(snapshot, buffer.getvalue())
                    if last_frame == 0.:
                        print("[Demo] First frame ready; policy and physics are running.", flush=True)
                    last_frame = now
                next_step = max(next_step + base.step_dt, time.monotonic())
                time.sleep(max(0., next_step - time.monotonic()))
        if args.report:
            args.report.write_text(json.dumps(exchange.state, indent=2))
        print("[Demo] Final state: " + json.dumps(exchange.state), flush=True)
    finally:
        env.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-root", type=Path, default=Path("/dynamimic"))
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--stage", type=int, choices=range(5), help="Default: checkpoint's saved stage")
    parser.add_argument("--width", type=int, default=960)
    parser.add_argument("--height", type=int, default=640)
    parser.add_argument("--fps", type=int, default=15)
    parser.add_argument("--steps", type=int, default=0, help="Stop after N policy steps; zero runs interactively")
    parser.add_argument("--report", type=Path)
    preliminary, _ = parser.parse_known_args()
    root = preliminary.project_root.resolve()
    sys.path[:0] = [str(root), str(root / "rl_games")]
    from isaaclab.app import AppLauncher
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    if min(args.width, args.height, args.fps) <= 0 or args.steps < 0:
        parser.error("Image dimensions/fps must be positive and steps nonnegative")
    args.checkpoint = (args.checkpoint or root / "outputs/2026-11-00/单手3.pth").resolve()
    if not args.checkpoint.is_file():
        parser.error(f"Checkpoint not found: {args.checkpoint}")
    args.enable_cameras = True
    os.chdir(root)
    exchange = Exchange()
    server = ThreadingHTTPServer((args.host, args.port), partial(APIHandler, exchange=exchange))
    Thread(target=server.serve_forever, daemon=True).start()
    app = None
    def interrupt(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    try:
        app = AppLauncher(args).app
        run(args, app, exchange)
    except KeyboardInterrupt:
        print("[Demo] Stopped.", flush=True)
    except Exception:
        traceback.print_exc()
        raise
    finally:
        server.shutdown()
        server.server_close()
        if app is not None:
            app.close()


if __name__ == "__main__":
    main()
