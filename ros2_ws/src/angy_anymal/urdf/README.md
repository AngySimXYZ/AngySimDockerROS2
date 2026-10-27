# anymal.urdf

The ANYmal C description the gait reads the legs from: a copy of the one the
simulator loads, `angysim_app/public/models/anymal_c_description/urdf/anymal.urdf`
in AngySim, itself vendored from
[ANYbotics/anymal_c_simple_description](https://github.com/ANYbotics/anymal_c_simple_description)
at `87b68511622f0f17e78d9ddca7d862f150a93fb4`.

Copyright 2020 ANYbotics AG, BSD 3-Clause: see `LICENSE`, beside this file.

Only the joints are read, so the meshes it names are not copied. If the
simulator's copy changes, copy it here again: the gait must walk the robot the
page simulates.
