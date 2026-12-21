# Bimanual tank and underwater camera visualizer

[Download Camera-rail.html](https://github.com/gavingavinchan/viscous-arm-simulation/raw/refs/heads/main/viewer/camera-rail/Camera-rail.html). Open the saved file in a browser with WebGL 2. If GitHub displays the source, use **Download raw file**. The HTML contains the scene, viewer and dependencies and runs offline.

In a checkout, open [Camera-rail.html](Camera-rail.html) directly. To get only the viewer from the repository root while keeping the current branch checked out, run the following commands.

```sh
git fetch origin main
git show FETCH_HEAD:viewer/camera-rail/Camera-rail.html > Camera-rail.html
```

## Explore the tank

- **Resting** shows the low fold with closed jaws. **Compare** keeps the same camera settings for a second pose. The poses are static, with no motion path inferred between them.
- **Distance from back wall** moves the lens along the center of the 85 cm tank length. **Camera pitch** measures the angle from straight down. Positive angles face the front wall.
- **J1 plane** places the lens between the two base axes, 24.5 cm from the rear wall. **Clear grasp** uses the sampled lines of sight to find a position for viewing the working jaws. Check the frame margin separately. A green circle means the ray to the grasp center is clear in the model.
- Choose **Base** to see the 6 mm arm flange, the 10 or 28 mm support plate and the separate 10 mm glass bottom. Toggle **Reach** to inspect individual and shared reach.

The inside floor measures 98 × 85 cm. The J1 axes are 46 cm apart. Tank heights of 55 and 63 cm are external. The lens stays 1 cm below the waterline with 2 cm freeboard. The two underwater fields of view are estimates. Validate optics, structural support and hardware clearance before fabrication. The reach samples use 45 cm water depth and do not certify a collision-free path for both arms.

## Edit and rebuild

Use Node.js 22 or newer and npm in this directory. Dependencies are pinned in the lockfile. Opening the existing HTML needs no development tools.

```sh
npm ci
npm run build
npm test
```

Edit [main.html](main.html) for layout and [viewer.js](viewer.js) for Three.js rendering, camera projection and controls. [build.mjs](build.mjs) embeds the scene, code and third-party notices. Commit the rebuilt HTML with source changes. The test rebuilds in memory and checks the distributed HTML byte for byte.

[scene.json.gz](scene.json.gz) is the frozen scene input for this build. It contains the CAD-derived arm meshes, Blender pose transforms, reach meshes, baked floor shadows and sampled visibility. Frames 0, 1, 51 and 101 represent rest, grasp, +5 cm and +10 cm. Visibility is sampled at 1 mm rail intervals for each working pose and each arm. The 10 mm plate lowers the geometry by 18 mm, so visibility uses the corresponding 18 mm increase in relative lens height. Changes to the arm geometry or joint poses require updated scene data. The build assembles the viewer from that snapshot and does not run Blender or MuJoCo.
