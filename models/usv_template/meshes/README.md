Put the hull / thruster meshes (.dae, .stl, .obj, .glb) of your USV here and
reference them from `model.sdf.in` as:

```xml
<mesh><uri>model://@ASSETS@/meshes/hull.dae</uri></mesh>
```

`@ASSETS@` resolves to this template folder, so all vehicle instances share
one copy of the meshes.

Use meshes for **visuals** only. Keep **collisions** as simple boxes/spheres
that approximate the displaced volume — the Gazebo graded-buoyancy system
computes buoyancy from collision shapes.
