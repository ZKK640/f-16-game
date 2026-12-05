# Credits

## Aircraft model

This work is based on ["F-16 Fighting Falcon - Fighter Jet - Free"](https://sketchfab.com/3d-models/f-16-fighting-falcon-fighter-jet-free-f0b00989e5634764848ef2c235c64db5)
by [bohmerang](https://sketchfab.com/bohmerang), licensed under
[CC-BY-NC-SA-4.0](http://creativecommons.org/licenses/by-nc-sa/4.0/).

The licence requires attribution, forbids commercial use, and requires any
modified version to carry the same licence. The mesh is not redistributed with
this source tree; `assets/models/` is gitignored.

## Weapons

["Missile"](https://sketchfab.com/3d-models/missile-81a345f9835342c989bae51a2574bd86)
by [martyn169](https://sketchfab.com/martyn169), licensed under
[CC-BY-4.0](http://creativecommons.org/licenses/by/4.0/). Attribution
required, commercial use allowed. Scaled to a real AIM-9's 2.87 m length and
brought into body axes; see `ObjectPlace` in `src/model/model_gltf.h`.

## Scenery

["low poly airport"](https://sketchfab.com/3d-models/low-poly-airport-c90d33875c824a1884a1dc936db405a3)
by [pilotcandle5470](https://sketchfab.com/runzew68), licensed under
[CC-BY-4.0](http://creativecommons.org/licenses/by/4.0/).

["Mountain Range 01"](https://sketchfab.com/3d-models/mountain-range-01-6dff907d427f4c9f8d301075f8019c82)
by [solararchitect](https://sketchfab.com/solararchitect), licensed under
[CC-BY-4.0](http://creativecommons.org/licenses/by/4.0/). Used as elevation
data rather than as a mesh: `tools/bake_mountain.py` resamples it into
`src/world/mountain_patch.h`, which the terrain function places around the
airfield.

Both require attribution and both permit commercial use.

## Flight dynamics data

Aerodynamic coefficients are the NASA TP-1538 tabulated model (Nguyen et al.,
1979, *Simulator Study of Stall/Post-Stall Characteristics of a Fighter
Airplane With Relaxed Longitudinal Stability*), as reproduced in Stevens &
Lewis, *Aircraft Control and Simulation*, Appendix A. Transcribed from the
reference implementation at
<https://github.com/wcleithinking/F16-Simulation-C>.

The F100 installed thrust deck and the engine spool dynamics come from the
Caltech F-16 reference model,
<https://www.cds.caltech.edu/~murray/projects/afosr95-vehicles/models/f16/f16_deq.f>.

## Third-party code

Vendored in `vendor/`, unmodified:

- [cgltf](https://github.com/jkuhlmann/cgltf) — MIT
- [stb_image](https://github.com/nothings/stb) — MIT / public domain
- [meshoptimizer](https://github.com/zeux/meshoptimizer) — MIT
