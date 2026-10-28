# Flip Policy Tools

This directory contains the independent offline conversion chain for the
RI-4438 backflip Tracking policy. It is intentionally separate from
`tools/model_convert`, whose contracts are fixed to the HIM/RUN policy.

## Model contract

The source model from `temp/backflip.onnx` must provide:

```text
obs       float32 [1, 69]
time_step float32 [1, 1]
actions   float32 [1, 12]
```

The source model also contains reference-frame outputs. The tool verifies that
the `actions` graph depends on `obs` only, not on `time_step` or the reference
outputs. It then extracts an action-only graph:

```text
obs [1, 69] -> actions [1, 12]
```

That graph is the one passed to RKNN Toolkit2. The reference data is kept out of
RKNN and loaded by the runtime from CSV.

## NPZ to CSV

The converter extracts:

```text
joint_pos                 [131, 12]
joint_vel                 [131, 12]
body_quat_w[:, 0, :]      [131, 4]
```

It requires 131 frames at 50 Hz (`dt=0.02`), finite values, the documented
joint order, and `quaternion_order=wxyz`. The CSV has one header row and 131
data rows with frame, time, 12 reference positions, 12 reference velocities,
and the base quaternion in wxyz order.

```bash
python3 tools/flip_policy/npz_to_csv.py \
  --input temp/ri4438_backflip.npz \
  --output robot/ri_4530/policy/flips/backflip_reference.csv \
  --force
```

## Validate and convert

The default paths use the files supplied under `temp/` and publish artifacts
under `robot/ri_4530/policy/flips/`:

```bash
bash tools/flip_policy/convert_flip_model.sh --validate-only
bash tools/flip_policy/convert_flip_model.sh --force
```

The full conversion requires the host-side ONNX, ONNX Runtime, NumPy, and RKNN
Toolkit2 Python packages. `--validate-only` performs source contract checks,
NPZ/CSV checks, action dependency checks, action-only extraction, and CPU
parity without importing RKNN Toolkit2.

Useful options:

```bash
bash tools/flip_policy/convert_flip_model.sh --dry-run
bash tools/flip_policy/convert_flip_model.sh --onnx PATH --npz PATH \
  --reference-csv PATH --action-only-onnx PATH --rknn PATH --metadata PATH \
  --target rk3588 --force
```

The generated deployment bundle is expected to contain:

```text
robot/ri_4530/policy/flips/
├── flip.rknn
├── flip_action.onnx
├── backflip_reference.csv
└── metadata.yaml
```

The checked-in bundle currently contains these artifacts under `robot/ri_4530/policy/flips/`.
`metadata.yaml` records `board_runtime_verified: false` until the RKNN model has
been loaded and exercised on the target board with its actual `librknnrt` and
driver. A successful host-side conversion is not a substitute for that check.

`metadata.yaml` records the source, reference, action-only and RKNN hashes,
the tensor contracts, frame timing, joint order, PD values from the deployment
document, and simulator parity. Board-side `librknnrt` verification remains a
separate step.

## Tests

From the repository root:

```bash
python3 -m unittest discover -s tools/flip_policy/tests -p 'test_*.py' -v
```

