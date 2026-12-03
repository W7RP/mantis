# Manifest

Recordings and videos kept outside git. Recordings live in `sim/recordings/<id>_<seed>/` and are regenerated with `scripts/record_all.sh 1`. Gazebo rendering is not bit-exact, so a re-recording gets new hashes; replays of one recording are identical. Videos are made by the command in `results/phase-2/videos.txt` into `build/videos/`.

## Phase 2

Renderer d3d12. Sim s includes the 2 s settle before each run; Wall s is how long recording took.

| File | SHA-256 | Scenario config | Seed | Plugin commit | Recorded at | Sim s | Wall s |
|---|---|---|---|---|---|---|---|
| `cal_yaw_constant_9011/bag/bag_0.mcap` | `4453fb4d8505fe86db027e9ef75ed6e7fc067287952ab2ca518ab22c1cb3c5c5` | `sim/scenarios/calib/cal_yaw_constant.toml` | 9011 | `2652ef3` | `d9b962e` | 10.0 | 11.9 |
| `cal_yaw_sine_9001/bag/bag_0.mcap` | `3c108eedfa3a674e6fe5149409cd026f8be30ff1a067b8421ea6dcf3786c3f63` | `sim/scenarios/calib/cal_yaw_sine.toml` | 9001 | `2652ef3` | `d9b962e` | 10.0 | 11.9 |
| `s1_pole20_v30_1111/bag/bag_0.mcap` | `16de36bbd9711628e12ede67c1f39801af9dd21272eef8f664200fc4340f8c20` | `sim/scenarios/dev/s1_pole20_v30.toml` | 1111 | `2652ef3` | `d9b962e` | 11.5 | 13.5 |
| `s1_pole30_v20_1101/bag/bag_0.mcap` | `ab952a499262b4dc38f78908a29323044cdaeb5d129c019ccc0d6ce18a20a5b4` | `sim/scenarios/dev/s1_pole30_v20.toml` | 1101 | `2652ef3` | `d9b962e` | 12.5 | 14.4 |
| `s1_pole30_v30_wrap_1131/bag/bag_0.mcap` | `ac68e30bd619ff2f4718fabc752845e09fdd774298a900bec7982c8ba6b921d8` | `sim/scenarios/dev/s1_pole30_v30_wrap.toml` | 1131 | `2652ef3` | `d9b962e` | 11.0 | 13.0 |
| `s1_pole40_v40_1121/bag/bag_0.mcap` | `fe9209e387f9d8e75f2b4d73267b3689165848f5a2137ff499fb337c96c4e0b3` | `sim/scenarios/dev/s1_pole40_v40.toml` | 1121 | `2652ef3` | `d9b962e` | 10.5 | 12.4 |
| `s2_box_left_v20_1201/bag/bag_0.mcap` | `0dfb47b6e1a8641f06e8f41ac6778ba348a78ffe78fff8db2214df4d19c3b6bf` | `sim/scenarios/dev/s2_box_left_v20.toml` | 1201 | `2652ef3` | `d9b962e` | 12.5 | 14.6 |
| `s2_box_right_v30_1211/bag/bag_0.mcap` | `e9233e7d899f884e662dc40dce016dffd2c76ae10b56e24b5f61fc7feff46299` | `sim/scenarios/dev/s2_box_right_v30.toml` | 1211 | `2652ef3` | `d9b962e` | 11.5 | 13.2 |
| `s2_pole40_left_v30_1221/bag/bag_0.mcap` | `0a368ca171913c91af19c2e5e144d5ca1e5a2d318f46aa2191e654153043fa5f` | `sim/scenarios/dev/s2_pole40_left_v30.toml` | 1221 | `2652ef3` | `d9b962e` | 11.0 | 12.8 |
| `s3_box_right_v20_1311/bag/bag_0.mcap` | `da61a1dd12ab46c34182a391724a12c60408051fb9413660894d023b260a3069` | `sim/scenarios/dev/s3_box_right_v20.toml` | 1311 | `2652ef3` | `d9b962e` | 12.5 | 14.5 |
| `s3_pole20_right_v40_1321/bag/bag_0.mcap` | `933dbb3d7f2621239a1560a84e5c9878732b3ac0fc3a3a2dda2c701370031c28` | `sim/scenarios/dev/s3_pole20_right_v40.toml` | 1321 | `2652ef3` | `d9b962e` | 10.5 | 12.3 |
| `s3_pole30_left_v30_1301/bag/bag_0.mcap` | `17df587978d37cb0f495e36a356b651d8e310da6ae4025c3ddc77882262eb66f` | `sim/scenarios/dev/s3_pole30_left_v30.toml` | 1301 | `2652ef3` | `d9b962e` | 11.0 | 13.1 |
| `s4_constant_v20_1411/bag/bag_0.mcap` | `94e05d735629105362f007a878f450e7e210c39c393fbb4f6c22eac19372978d` | `sim/scenarios/dev/s4_constant_v20.toml` | 1411 | `2652ef3` | `d9b962e` | 17.0 | 19.3 |
| `s4_sine_pole_aside_v30_1421/bag/bag_0.mcap` | `b8fe5fe4f313ab95f7365b76c653b25b33ed3e9d28c768003745a62c3aff4174` | `sim/scenarios/dev/s4_sine_pole_aside_v30.toml` | 1421 | `2652ef3` | `d9b962e` | 17.0 | 19.3 |
| `s4_sine_v20_1401/bag/bag_0.mcap` | `92cb92963c0dfa07bda3f066136954671b942d16000b10cd8b188ea05d5cf203` | `sim/scenarios/dev/s4_sine_v20.toml` | 1401 | `2652ef3` | `d9b962e` | 17.0 | 19.4 |
| `s5_sine_box_v20_1531/bag/bag_0.mcap` | `f1355d27ec32a0148218f498aa939468c9a30c2e2defbf663a85c617b1b6bdd9` | `sim/scenarios/dev/s5_sine_box_v20.toml` | 1531 | `2652ef3` | `d9b962e` | 12.5 | 14.5 |
| `s5_sine_pole20_v40_1521/bag/bag_0.mcap` | `bb97c2e532b8d1f3c4d07c83d60681ae4df119ab582a2cf6611ca7ac8578e4d6` | `sim/scenarios/dev/s5_sine_pole20_v40.toml` | 1521 | `2652ef3` | `33a1b6c` | 10.5 | 12.8 |
| `s5_sine_pole30_v20_1501/bag/bag_0.mcap` | `ae7ce00bc4e22403f26215e2118ebd3935bdb0547e78f197a2afd433af803d70` | `sim/scenarios/dev/s5_sine_pole30_v20.toml` | 1501 | `2652ef3` | `d9b962e` | 12.5 | 14.8 |
| `s5_sine_pole40_v30_1511/bag/bag_0.mcap` | `a21d9e5a2ae488e6a6d5a843d9ac6ae951e0446982ab0a6b769b477f2831ea0d` | `sim/scenarios/dev/s5_sine_pole40_v30.toml` | 1511 | `2652ef3` | `d9b962e` | 11.5 | 13.8 |
| `s6_cluttered_none_v20_1621/bag/bag_0.mcap` | `f44be827f081a7ac496420c215129a11f7d41e74f5603a1ffa7e8e09bd030f53` | `sim/scenarios/dev/s6_cluttered_none_v20.toml` | 1621 | `2652ef3` | `d9b962e` | 17.0 | 19.8 |
| `s6_cluttered_pole_v30_1611/bag/bag_0.mcap` | `a992101a4655d69e44184f85a2e08818cfe925f73fe73c6ae89fee2f19f8d9a3` | `sim/scenarios/dev/s6_cluttered_pole_v30.toml` | 1611 | `2652ef3` | `d9b962e` | 11.5 | 13.5 |
| `s6_lowcontrast_pole_v20_1601/bag/bag_0.mcap` | `d0f722627a0a917c8dc7b5acb62ba98d74b53e79c356bb8f444fac273f8765c4` | `sim/scenarios/dev/s6_lowcontrast_pole_v20.toml` | 1601 | `2652ef3` | `d9b962e` | 12.5 | 14.5 |
| `s7_camera_stop_v20_1701/bag/bag_0.mcap` | `4b69a1263a8a2cfad0ff251008ce58f3330e4ce1aaa97209a2f4aff95b540c30` | `sim/scenarios/dev/s7_camera_stop_v20.toml` | 1701 | `2652ef3` | `d9b962e` | 10.0 | 11.9 |
| `s7_gyro_stop_v30_1711/bag/bag_0.mcap` | `91083c49c0d7a517baef9ce05460858adaf1c2fd4f52491409c2d4009226049b` | `sim/scenarios/dev/s7_gyro_stop_v30.toml` | 1711 | `2652ef3` | `d9b962e` | 10.0 | 11.9 |
| `cal_yaw_sine_9001.mp4` | `32e79371979f4b09d9d475d9c1b21a6e78f3005d4defb5aff30ef1fe88590706` | video of `cal_yaw_sine_9001` | | | | | |
| `s1_pole30_v20_1101.mp4` | `a1ef1f6cc5ea1e0d156aae2090c6182e83b67cf5973c8302ae837c010b740553` | video of `s1_pole30_v20_1101` | | | | | |
| `s5_sine_pole30_v20_1501.mp4` | `544cb42cb94b4864735a336a3a368afda3ee024a0ccfbc8e926d9eb57590c49b` | video of `s5_sine_pole30_v20_1501` | | | | | |

## Phase 5

Demo video of a closed-loop run, made by the command in `results/phase-5/video.txt` into `results/phase-5/` (kept out of git) and copied to `Z:\Projects\mantis-phase5\`. Closed-loop runs live in `sim/runs/` (outside git); `results/phase-5/run_provenance.txt` lists them, and `results/phase-5/scores_*.txt` score them.

| File | SHA-256 | Scenario config | Seed | Plugin commit | Flown at | Sim s | Wall s |
|---|---|---|---|---|---|---|---|
| `phase5_demo_s1_pole30_v20_1101.mp4` | `8ab168dd1472ff2603c57f0e4667533445d5c4e93b0e3aec639a6b53c6ed2df8` | `sim/scenarios/dev/s1_pole30_v20.toml`, closed loop, `--capture --hold-s 5` | 1101 | `2652ef3` | `87604ef` | 17.5 | 631.1 |
