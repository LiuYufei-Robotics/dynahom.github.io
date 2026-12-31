# DynaHOM project page

A lightweight, anonymous research project website for GitHub Pages. The layout follows the academic presentation style of HandMimicX, with an independent implementation and DynaHOM content.

## Browser preview

Serve the repository over HTTP or HTTPS and open a WebGL 2 browser.
The simulator loads the selected robot, its MuJoCo 4.2.0 model and an ONNX
actor. A worker runs physics and inference locally. All web assets use
relative paths so the page can be hosted under a project subdirectory.

```bash
python3 -m http.server 8000 --bind 127.0.0.1
```

Open [Interactive Demo](http://127.0.0.1:8000/#interactive) or use the
standalone links below. The selected scene is also preserved in the
homepage URL, for example `?scene=dual#interactive`.

| Scene | Actor | Initial state | After pickup |
| --- | --- | --- | --- |
| [Single hand on a conveyor](demo/?scene=single) | G1-D Dex3 v3, 149 → 10 | 038, original Isaac ID | Follow a sequence of random pose targets |
| [Both hands on a conveyor](demo/?scene=dual) | Dual Dex3 v2, 242 → 18 | 001 out of 64 | Track a center position in three dimensions |
| [Three-finger tabletop](demo/?scene=desktop) | G1-D Dex3 v3, 149 → 10 | Random DOM v25 object and launch | Move and rotate the target |
| [Franka tabletop](demo/?scene=franka) | Panda tracking, 65 → 8 | Random DOM v25 object and launch | Track the target with object symmetry |

**Reset** draws another start, including possible misses. **Replay** repeats
the current launch. Both keep the camera where you left it. Drag to orbit,
scroll to zoom or use **Front** and **Close-up**. The arrow at the edge of the
view indicates an approaching object outside the frame.

Use **Set up object** or **Set up parcel** to edit the starting pose, then
**Start grasp**. After pickup, move the target or choose **Next random target**.
The single-hand conveyor automatically samples another goal after a stable
hold or a timeout. Adjusting a goal manually turns off automatic sampling.
Both tabletop scenes show the sampled green frame at launch. Dex3 draws a
new pose at lift-off. Franka carries the object to the first frame shown at
launch. **Next random target** samples a new position and a 15°–30° rotation
around a random 3D axis for either robot. **Pose axes** shows the current
and desired orientations.

- Both conveyors run at 120 mm/s. The speed is read-only. Use the launch
  number to select one of 86 single-hand starts or 64 dual-hand starts.
  The single-hand picker retains the original Isaac IDs whose entire parcel
  fits in the front view. Reset and random placement also check the current
  camera. If no start fits a custom view, they use the front-view pool.
  Choosing **Front** restores that view.
- Both tabletop scenes sample the same 469 models across four families and
  two source groups, with ten Isaac Lab launches per model. Each record
  includes object pose, linear and angular velocity, mass, friction and
  table motion. Launch speed spans 350–700 mm/s. Direction depends on the
  object geometry, rolling motion and usable table area.
- Each tabletop tab draws its own launch when opened. To compare robots,
  open [Panda 0114](demo/?scene=franka&start=0114) and select 0114 in
  the Dex3 dropdown. The bottle and the first target are both visible
  at launch. A manual pose edit applies only to the current scene.
- Both tables run at 240 Hz. The controllers run at 60 Hz for Dex3 and 25 Hz
  for Panda. Panda retains its DOM90 actor, maps the shared object frame
  to its own base and waits for distant objects to enter its approach region.
  It tracks distant targets in local steps of up to 10 cm per axis. The
  orientation metric ignores rotations of round objects and spin around
  the long axis of cans and bottles. The wider DOM v25 object set includes
  models that can exceed the opening of the parallel gripper.

The displayed heading is measured from world +X. Each object is a free rigid
body after launch. MuJoCo contacts, noise-free sensing and the browser grip
checks can give different outcomes from Isaac Lab. Publishing this site makes
the ONNX weights and the robot and object meshes accessible to visitors.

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
- The title video starts muted and loops automatically while in view. The
  player tries `materials/tabletop_hero_1920.mp4` first, then a WebM version
  and the original MP4. The pause control keeps the video paused when you
  scroll back. The presentation video is `demo/submit_video.mp4`.
- `materials/fonts/` contains local Newsreader web fonts and the SIL Open
  Font License. The homepage makes no third-party requests for fonts.
- Paper and code links are omitted until resources are available.
- The title wording and abstract body follow the latest Overleaf cloud paper (`main.tex` and `sec/0_abstract.tex`). The page heading omits the colon after DynaHOM, and its abstract omits the paper's final project-page link. No author line is displayed.
- The framework figure is `materials/pipeline_v2.jpg`. The six real-world tasks are in `materials/real_robot.jpg`. Both figures open at full resolution.

## GitHub Pages

Enable **Settings → Pages → Deploy from a branch → main → / (root)**. The repository contains `.nojekyll` and requires no build or dependencies.

## Anonymous review

All assets use relative URLs and the page has no external fonts, scripts, analytics, or author links. Check images and any added media for identifying content before sharing. To mirror the page through Anonymous GitHub, select this repository and enable **GitHub Pages** in the display settings. Use the generated website URL for reviewers.

On Anonymous GitHub or in an opaque origin, the homepage renders the demo in
a `srcdoc` frame. The embedded and standalone views load the selected scene
from local script bundles. A Blob worker runs the same MuJoCo and ONNX modules
as the regular site. Other hosts can also switch to the bundles if the
browser cannot load the ONNX runtime module. No simulation server is required.

After editing `demo/index.html` or the modules or assets under `demo/mj/`,
run `python3 tools/pack_demo.py` and commit the updated `demo/packed/` directory.
Run `python3 -m unittest discover -s tests` to check the packed files. To test
the review view, serve the site with both of these response headers.

```http
Content-Security-Policy: sandbox allow-scripts allow-popups allow-forms allow-modals
X-Frame-Options: SAMEORIGIN
```
