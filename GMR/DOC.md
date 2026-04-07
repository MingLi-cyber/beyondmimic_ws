# IK Config
In our ik config such as `smplx_to_g1.json`, you might find following params. I add annotations here for your understanding.
```json
"ik_match_table1": {
        "pelvis": [ # robot's body name
            "pelvis", # corresponding human body name, here we are using "pelvis" as example
            100, # weight to track 3D positions (xyz)
            10, # weight to track 3D rotations
            [
                0.0, # x offset added to human body "pelvis" x
                0.0, # y offset added to human body "pelvis" y
                0.0 # z offset added to human body "pelvis" z
            ],
            [
                # the rotation (represented as quaternion) applied to human body "pelvis". the order follows scalar first (wxyz)
                0.5,
                -0.5,
                -0.5,
                -0.5
            ]
        ],
      ...
```

Other top-level fields:

- `robot_root_name`: robot root/body used as the base frame of retargeting.
- `human_root_name`: source human root/body name. For SMPL-X this is usually `pelvis`; for BVH it is often `Hips`.
- `ground_height`: z offset used to compensate the source motion against the robot ground plane.
- `human_height_assumption`: reference human height for scaling. If you pass `actual_human_height`, GMR uses `actual_human_height / human_height_assumption` to rescale `human_scale_table`.
- `human_scale_table`: per-body scale on local offsets relative to the human root. It is mainly used to match limb length / body proportion differences.
- `use_ik_match_table1`: whether to run the first IK solve.
- `use_ik_match_table2`: whether to run a second IK solve after table1.

Why are there two IK tables?

- They are two sequential IK stages, not two different file formats.
- GMR first solves `ik_match_table1`, integrates the robot state, then optionally solves `ik_match_table2` from that updated pose.
- In practice, table1 is usually the main coarse/full-body target set, while table2 is a refinement pass with different weights.
- Some robots only use table1, so `use_ik_match_table2` can be `false`.
