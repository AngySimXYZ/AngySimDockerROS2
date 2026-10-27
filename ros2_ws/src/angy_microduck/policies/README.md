# Microduck policies

`velstand.onnx` is Pollen Robotics' walking policy for the Microduck, the one
the robot ships with: it walks, stands still at zero command, and gets up after
a fall. Copied unchanged from the Hugging Face model repository
[pollen-robotics/microduck-policies](https://huggingface.co/pollen-robotics/microduck-policies)
at commit `665ae4eb20bfe13bca1ef4ea6d4bb6b4a096e448`, under the Apache License
2.0 (`LICENSE`, beside this file).

- sha256: `2fc7f8ee6acd7d0d3f66a99927b5d5a56589aeed02ec714de329b252d5ccf492`
- trained as `Mjlab-VelStand-Rough-Backlash-MicroDuck` in
  [pollen-robotics/microduck_rl](https://github.com/pollen-robotics/microduck_rl)
  at `3750776`, the commit `microduck_sim.urdf` takes its physics from
- 61 numbers in, 14 out, at 50 Hz; the observation normaliser is inside the file

In AngySim, the scenario `microduck.json` runs it in the page, through
onnxruntime-web; its `drive` lists the observation term by term.
