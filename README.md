# ELEPRESS — 宇树 G1 电梯按钮自主按压

把「按电梯按钮」这一段封装好，方便整合进整场比赛流程。

- **r3z02**：远/近两段式接近 → 对准后**自动按下**（检测到 `[PRESS_READY]` 自动发 `PRESS`，无需人工输入 PRESS；按 `r` 收回 / Ctrl+C 取消）。
- **r3z03**：在 r3z02 基础上，**只把前伸速度加快**（举手姿势向前伸 `0.28 → 0.40 rad/s`），其余完全相同。

> 起点仍需人工输入 `RUN`。运动全部由人触发；本仓库只是代码/工具，不包含任何自动上电即动的逻辑。

---

## ⚠️ 目录结构必须保持“兄弟目录”关系

脚本内部大量使用 `Path(__file__).resolve().parent.parent / 'GuideBot_xxx'` 来定位依赖，
**要求 repo 根目录 = `GuideBot_goal_press_11` 的父目录**，且下列目录名不可改：

```
<repo根>/
├── GuideBot_goal_press_11/     # 主程序（run_forward_soft_r3z0X.py 等）
├── GuideBot_arm_preset_01/     # native/*.hpp 头文件
├── GuideBot_wall_target_press_01/
├── GuideBot_wall_target_reach_01/
├── GuideBot_arm_geometry_01/   # 运动学/网格/read_state_pose_safe
├── GuideBot_elevator_call_01/  # assets/kinematics/g1_23dof.urdf
└── GuideBot_vision_fast_20261213b/  # 视觉 + 视频流
```

克隆后**直接 cd 进 `GuideBot_goal_press_11/` 运行**即可（此时 `.parent` 正好是 repo 根）。

---

## 依赖

| 类别 | 依赖 |
|---|---|
| Python | `/usr/bin/python3` + `numpy` `scipy` `opencv-python` |
| 机器人 SDK | `unitree_sdk2`（默认 `/opt/unitree_robotics/unitree_sdk2`，二进制已设 rpath） |
| 视觉 | RealSense D435i + `librealsense2` + OpenCV（`stream_fast`） |
| 平台 | G1 EDU+ aarch64；手臂 23dof（URDF 已随仓库附带） |

运行前设 `OPENBLAS_NUM_THREADS=1`（避免多线程 BLAS 抢核拖慢控制）。

---

## 运行前提（现场人工确认）

1. **停掉导航 / guidebot-nav-guard docker**，否则驱动会报 `[STOP] 其他动作/导航程序尚未退出`。
2. 机器人站立、脚下平整、周围 1m 内无人无障碍。
3. **SLAM 已把机器人带到电梯前约 1m、面向电梯**（定位由导航负责，本任务不接管底盘导航）。
4. 视觉服务已在跑（见下）。

---

## 视觉 / 视频流服务

```bash
cd GuideBot_vision_fast_20261213b
python3 panel_web.py            # HTTP :8765
```

- 需要先插好 RealSense D435i（`stream_fast` 会枚举相机；本机未插会报 `No device`）。
- 墙面按钮目标由该服务维护，driver 通过 `http://<机器人IP>:8765/api/...` 读取。
- **BASE 地址写死在** `GuideBot_goal_press_11/run_residual3.py` 与 `run_forward_soft_r3z02.py`（现为 `http://100.101.36.77:8765`）。换机器人 / 换 IP 时改这里。
- 现场看画面：浏览器打开 `http://<机器人IP>:8765/wall`。

---

## 相机标定文件

驱动硬编码读取：

```
~/.local/state/guidebot/camera_body_calibration_01/current.json
```

本仓库附带一份**示例标定** `state/camera_body_calibration_01/current.json`。请改用**你自己机器人**的标定，或把示例拷到上述路径：

```bash
mkdir -p ~/.local/state/guidebot/camera_body_calibration_01
cp state/camera_body_calibration_01/current.json ~/.local/state/guidebot/camera_body_calibration_01/current.json
```

---

## 运行

```bash
cd GuideBot_goal_press_11
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 run_forward_soft_r3z02.py   # 对准后自动按
# 或
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 run_forward_soft_r3z03.py   # 同上，前伸更快
```

流程：输入 `RUN` → 自动逼近（远距一步直达约 0.49m，近距小步对中）→ `[ARM_READY]` → 手臂前伸对准 →
**检测到 `[PRESS_READY]` 自动 `PRESS`**（打印 `[AUTO_PRESS]`）→ 按压/上右扫 → 收回。
随时按 `r` 收回手臂、Ctrl+C 取消。

---

## 编译（可选 —— 仓库已附 aarch64 预编译二进制）

预编译二进制（适用于 G1 EDU+ aarch64 + 上述 SDK）：

```
GuideBot_goal_press_11/build/base_adjust_soft
GuideBot_goal_press_11/arm_residual3/build/target_press_quick_deep2
GuideBot_goal_press_11/arm_residual3/build/target_press_quick_deep3
GuideBot_arm_geometry_01/build/read_state_pose_safe
GuideBot_vision_fast_20261213b/stream_fast
```

需要自己重编时，用仓库根目录相对路径的新脚本（**原始 `build_quick_deep*.sh` / `build.sh` 里的
`-I/home/lxy/...` 是旧机器绝对路径，请用下面这些或自行改路径**）：

```bash
# 基础避障移动
bash GuideBot_goal_press_11/build_soft_local.sh
# 手臂按压 deep2 / deep3（对应 r3z02 / r3z03）
bash GuideBot_goal_press_11/arm_residual3/build_deep2_local.sh
bash GuideBot_goal_press_11/arm_residual3/build_deep3_local.sh
# 读取手臂姿态
bash GuideBot_arm_geometry_01/build_read_state_pose_safe.sh
```

---

## 代码依赖关系（Python 导入闭包）

```
run_forward_soft_r3z02/03.py
 ├─ run_residual3.py  (BASE 地址、stderr 抓取、helpers)
 │    ├─ stance.py                      → press_contact_planner.py
 │    └─ approach_scene.py
 ├─ approach_scene_avg_nodepth4.py      (视觉观测，容差放宽版)
 └─ press_contact_planner_wiggle2.py
      ├─ hover_search_r3.py  (GuideBot_wall_target_press_01)
      │     └─ kinematics / reach110_50_plan / reach_clearance (GuideBot_arm_geometry_01)
      └─ gravity_model.py     (GuideBot_wall_target_press_01)
            └─ press_planner.py → planner.py (GuideBot_wall_target_reach_01)
```

---

## 公开仓库提醒

本仓库为 **PUBLIC**，代码中含内部网络地址（如 `100.101.36.77`）与机器人本地路径（`/home/lxy/...`）。
**请不要往仓库里放任何密码 / 密钥。**
