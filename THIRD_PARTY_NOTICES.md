# Third-party notices

The root [MIT license](LICENSE) covers the repository's original code. It
does not change the license of third-party models, meshes, viewers or
other material incorporated into the simulation or its exported replay.

- **Cyberbotics Webots R2025a robot and environment models:** the repository
  references models and assets from the Webots library. The included
  [ScaraT6Cell.proto](protos/ScaraT6Cell.proto) derives from the library's
  [ScaraT6.proto](https://github.com/cyberbotics/webots/blob/R2025a/projects/robots/epson/scara_t6/protos/ScaraT6.proto).
  Its original Apache-2.0 designation and modified-file header are
  retained. A copy of the
  [Apache License 2.0](LICENSES/Apache-2.0.txt) is included. Other referenced
  assets retain their upstream terms; check the corresponding source
  model before redistributing it independently.
- **Exported scene and replay:** the Webots scene/replay assets under
  `site/` and captured views under `docs/` incorporate visual material
  from the simulation. The repository does not purport to relicense the
  upstream model assets.
- **Webots HTML5 viewer:** the published page loads
  `WebotsView.js` from Cyberbotics' R2025a viewer service, subject to its
  upstream terms. It is not bundled as MIT code here.
- The project acknowledges inspiration from
  [NicolasBrochen/palletizer-cell-webots](https://github.com/NicolasBrochen/palletizer-cell-webots),
  as described in the README.

Robot/product names identify modeled equipment, not endorsement,
certification, or an official hardware integration.
