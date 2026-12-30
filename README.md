# DynaHOM project page

A lightweight, anonymous research project website for GitHub Pages. The layout follows the academic presentation style of HandMimicX, with an independent implementation and DynaHOM content.

## Browser preview

Serve this directory over HTTP or HTTPS. The default demo uses the G1-D
URDF converted to MJCF, MuJoCo 4.2.0 WASM, a Dex3 single-hand ONNX actor
and Three.js. All resources are relative and local. The browser worker runs
inference and physics. A WebGL 2 browser is required.

```bash
python3 -m http.server 8000 --bind 127.0.0.1
```

Open http://127.0.0.1:8000/#interactive or http://127.0.0.1:8000/demo/.
The moving conveyor runs from right to left in front of the robot. The
browser defaults to the Stage 4 distribution of the available Dex3
checkpoint. Each numbered start loads the robot base, all 30 joints, parcel,
speed and interception target from an Isaac Lab reset. Start 038 is an
example with a successful transfer. Select **Reset** to draw from all 100
starts, including failures. Select a number to repeat a start.

- Stage 4 uses a variable speed of 40–450 mm/s. Select 70 or 120 for a
  comparison at a fixed speed. The matching Isaac reset keeps the same
  robot pose and adjusts the approach distance. Off is a stationary test.
- Use **Set up parcel** to edit the starting pose, then **Start grasp**.
  Edited poses go beyond the recorded resets.
- Leave **Auto-place in the side tray** on to watch a complete attempt.
  The actor follows pose targets through pickup and transport. A controller
  opens the fingers over the tray. Contact, gravity and friction determine
  where the parcel lands. Success requires stable contact with the tray floor.
- Turn off auto-place to move the target after lift-off. Drag to orbit, scroll
  to zoom or choose **Close-up**. Space pauses with the view focused.
  Use arrows and bracket keys to move the target or R to sample another.
- **Run again** repeats the current start. The original simulation diagnostics
  and Docker workflow are described in `../lab/README.md`.

This version uses the available G1-D Dex3 playback weights and a procedural
12 × 5.5 × 6 cm box. The tray and transfer sequence are local additions.
Only distribute the browser assets if you can share the meshes and policy.

## Original Isaac Lab HTTP backend (optional)

To use the original API instead of the in-browser worker, append
`?engine=isaac` before the fragment. For example, open
`http://127.0.0.1:8000/?engine=isaac#interactive`. This legacy mode requires
the original checkpoint and backend. The instructions below describe the
original Isaac project and hardware. Use ../lab/isaac for local headless tests
with the available Dex3 playback checkpoint.

Run the homepage with a live Isaac Lab policy backend:

```bash
python3 demo/launch.py
```

Open **http://127.0.0.1:8000/?engine=isaac#interactive**. The homepage embeds
`demo/index.html` directly after the video. **Open in new tab** opens the
same controls at http://127.0.0.1:8000/demo/?engine=isaac. Both views share one simulator.
When running remotely, forward the server port over SSH and open the forwarded
homepage in your browser. The launcher uses the existing local
`dynamimic-isaaclab:20260708` Docker base image and
`~/Data/dynamimic/outputs/2026-11-00/单手3.pth`. It starts a separate GPU container,
mounts code/checkpoints read-only, and serves the homepage and simulator API from
one local origin. On first launch it builds `dynahom-interactive:local`, adding
the vendored rl_games dependencies Gym 0.23.1 and tensorboardX 2.6.5; this needs
package download access. NVIDIA shader caches persist in the Docker volumes
`dynahom-demo-kit-cache` and `dynahom-demo-ov-cache`. Ctrl-C stops the server and its own container. It does not
restart existing training containers. First startup includes Isaac Sim initialization.

```bash
python3 demo/launch.py --project-root /path/to/dynamimic --port 8001
```

The front camera looks across the table at the robot. The policy starts grasping
automatically. Choose **Set up parcel** to begin a new scene and edit
the box with physics paused. **Start grasp** runs the policy from that placement.
Once the box is held and lifted, the pose controls adjust the green target bbox.
You can also pause while holding the box, edit the target, then resume to watch
the policy follow it. The buttons work with a mouse or touch. Click the front
view to use keyboard shortcuts.

| Control | Tabletop setup | After grasp |
| --- | --- | --- |
| R | Randomize position and yaw on the current face | Sample a reachable 3D target pose |
| Move buttons | Slide 3 cm, also with W A S D | Move 3 cm, arrows for height/side and [ / ] for depth |
| Roll / Pitch buttons | Turn onto the adjacent face, 90° | Rotate the target about its local X / Y axis, 15° |
| Yaw buttons or Q / E | Turn 15° about the table normal | Turn the target 15° about the table normal |
| X | Show pose axes on the object | Show axes on the object and target |
| Enter / Space | Enter starts the grasp | Space pauses or resumes |
| Backspace | Reset the placement | Reset the episode and policy |

Directions are relative to the front view. **Far** moves the box toward the
robot and **Near** moves it toward the camera. The axes are red X, green Y and blue Z.

The demo uses one G1-D Dex3 left hand and a generated 12 × 5.5 × 6 cm box
on a stationary support surface. It uses the checkpoint's saved curriculum
stage (E, index 4, for `单手3.pth`), including the saved action range. `--stage`
can select another stage only if that checkpoint's playback contract permits it.
This is simulation, with no real-robot transport.
The environment automatically establishes the checkpoint's first carry target
after capture. Subsequent targets change only on request, including after
success. If a grasp from an edited placement ends, the editor restores that
placement so you can retry or change it. Automatic demonstration episodes
continue with a fresh placement.

Implementation:

- `demo/worker.py` restores the checkpoint's task metadata, policy action
  transform, observation normalizer, 149-dimensional observation construction,
  SAPG condition and original joint controller. It loads weights without restoring
  training rollout state. The worker renders the target bbox and optional pose
  axes as USD curves. The base stays aligned with the camera, and torso yaw
  starts within one degree of straight ahead. The policy can turn freely during a grasp.
- `demo/poses.py` limits tabletop placement to the stage pickup region and
  the oriented box footprint. Starting a grasp supplies the chosen pose to the
  standard episode reset before robot collision checks and pickup observations.
  Random targets use the training sampler. Manual targets use the measured
  grasp, IK and the task's workspace and path checks. An infeasible edit leaves
  the current target in place. During tracking, the policy moves the physical box.
- Demonstration-only configuration selects procedural boxes, stationary pickup,
  manual goal progression and long carry timeouts. It keeps the DOM observation
  fields but does not load the DOM mesh catalog, so those training source assets
  are unnecessary. Changes are confined to this process; training files and
  checkpoint contents are preserved. These scene changes still require rollout
  validation and do not guarantee the policy succeeds from every reset.
- `demo/server.py` serves static files and proxies state/JPEG/commands. HTTP
  threads queue commands; the simulation thread owns policy/physics/rendering.
- `demo/launch.py` supplies NVIDIA Vulkan and EGL manifests from the host when
  present. A fresh container avoids stale GPU access in long-running containers.

For an already configured Isaac Lab Python environment, run the two processes
directly (set `--project-root` to the training repo):

```bash
/path/to/isaac-python demo/worker.py --project-root /path/to/dynamimic --headless
python3 demo/server.py
```

Verify HTTP behavior without Isaac Sim:

```bash
python3 -m unittest discover -s tests -v
python3 -m py_compile demo/worker.py demo/poses.py demo/server.py demo/launch.py
node --check demo/app.js
```

In a Chromium smoke test on 2026-11-27 with an RTX 4090 and `单手3.pth`,
the target was raised 3 cm and turned 15° while the grasp was paused.
The object's pose and the policy step count stayed fixed during the edits.
After resuming, the policy reached the edited target at 2.1 cm and 4.8°
error, then reached a random target at 1.5 cm and 7.3° in the same grasp.
In tabletop setup, turning the box from flat to upright raised its center by
3 cm. The next grasp used the position and orientation selected in the editor.

## Edit

- `index.html`: project title, summary, sections, and embedded styles.
- `materials/`: project figures and video poster. The video is `demo/submit_video.mp4`.
- Paper and code links are omitted until resources are available.
- The title wording and abstract body follow the latest Overleaf cloud paper (`main.tex` and `sec/0_abstract.tex`). The page heading omits the colon after DynaHOM, and its abstract omits the paper's final project-page link. No author line is displayed.
- The framework figure is `materials/pipeline_v2.jpg`. The six real-world tasks are in `materials/real_robot.jpg`. Both figures open at full resolution.

## GitHub Pages

Enable **Settings → Pages → Deploy from a branch → main → / (root)**. The repository contains `.nojekyll` and requires no build or dependencies.

The repository is `LiuYufei-Robotics/dynahom.github.io`. Its project site is https://liuyufei-robotics.github.io/dynahom.github.io/.

## Anonymous review

All assets use relative URLs and the page has no external fonts, scripts, analytics, or author links. Check images and any added media for identifying content before sharing. To mirror the page through Anonymous GitHub, select this repository and enable **GitHub Pages** in the display settings. Use the generated website URL for reviewers.
