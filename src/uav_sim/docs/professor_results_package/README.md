# Professor Results Package / 教授结果材料包

This directory contains the bilingual description and data for the latest
complete four-VTOL PX4/Gazebo run. / 本目录包含最新一次完整四机 VTOL
PX4/Gazebo 实验的中英文说明、输入数据、实际数据、指标与结果图。

| File | Purpose |
|---|---|
| `UAV_Simulation_Results_CN.md` | 中文核对版 |
| `UAV_Simulation_Results_EN.md` | English report to send to the professor |
| `EMAIL_TO_PROFESSOR_EN.md` | Suggested English email |
| `UAV_reference_trajectory.xlsx` | 200 Hz nominal Excel reference |
| `Gazebo_actual_results.xlsx` | Final 50 Hz-class PX4/Gazebo actual export |
| `final_gazebo_results.png` | English result figure |
| `final_metrics.csv` | Per-UAV metrics for tables |
| `final_metrics.json` | Machine-readable full metrics |

The analyzed source export was
`/home/lu/uav_sim_results/gui_exports/gui_20260822_220244_473512/`.
Metrics were evaluated over 8–90 s by
`src/uav_sim/scripts/analyze_gazebo_results.py`.

To convert the English Markdown report to Word while keeping the image and
equations, run from this directory:

```bash
pandoc UAV_Simulation_Results_EN.md \
  --from=gfm+tex_math_dollars \
  --resource-path=. \
  -o UAV_Simulation_Results_EN.docx
```

中文转换命令：

```bash
pandoc UAV_Simulation_Results_CN.md \
  --from=gfm+tex_math_dollars \
  --resource-path=. \
  -o UAV_Simulation_Results_CN.docx
```

## Checksums

```text
7d350df532c4a97ef4226c39e5d6ba3578d423c50509b091e353e50822ef5c47  UAV_reference_trajectory.xlsx
07c939fe823f61e63f153bb65fb47e296265d8c1d44eacb6d2fc4baf7dd12fa6  Gazebo_actual_results.xlsx
b24431a6a9cde4901862d24da189a0e0ff2e45370fd87f8512f2cbf32a4cace5  final_gazebo_results.png
b155fe0c2cd3c9d1d2ba94e4dd9a8757e9c48051b43bbbb239126cb4a809324e  final_metrics.csv
2a3fd80c32cebc1c63d9ce6d75d98fc31f6fd6a37be7d17c1e69fd665cd5b566  final_metrics.json
```
