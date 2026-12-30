---
name: slam-demo-pipeline
description: 端到端 ROS 2 SLAM/Nav2 建图、5 cm 同源 2D/3D 交互可视化与确定性短视频出片工作流。适用于需要将任意建筑或工业场景模型转化为标准 ROS 2 map_server 栅格地图、离线交互演示页及 1080p 技术演示视频，并通过全量自动化质检门禁验收的任务。
---

# SLAM 端到端演示与出片工作流（slam-demo-pipeline）

本 Skill 定义从**三维/平面场景几何**到 **ROS 2 SLAM/Nav2 栅格地图**、**2D/3D 同源离线交互页**、**确定性 1080p 演示视频**及**自动化质检门禁**的标准 4 段流水线。所有产物遵循“单一 5 cm 栅格数据源”原则，杜绝降采样失真、穿墙回退与音频削波。

---

## 一、适用场景

- 将多楼层/单楼层建筑或园区场景模型（HTML/CAD/JSON/网格）转化为标准 ROS 2 `map_server` 占据栅格地图（`.pgm` + `.yaml` + `waypoints.json`）；
- 构建与 ROS 地图严格同源的离线 2D/3D Nav2 路径规划、动态避障与跨层移载交互演示页（`file://` 零外链）；
- 基于同一 3D 交互页执行确定性逐帧渲染，合成无版权风险配乐与真峰值限幅音轨，输出可直接发布的 1080p 30fps 技术演示视频；
- 交付前执行单命令全量自动化质检门禁，输出结构化 `qa-report.md`。

---

## 二、标准输入 / 输出契约

### 输入契约
| 输入项 | 说明 |
|---|---|
| 原始场景源 | 建筑/园区 3D 模型、平面图或参数化几何定义 |
| 机器人物理与 Nav2 参数 | `robot_radius`（如 `0.22 m`）、`safety_margin`（如 `0.05 m`）、`resolution`（默认 `0.05 m/px`）、`inflation_radius`、`cost_scaling_factor` |
| 脱敏词表（可选） | 对外展示需屏蔽的业务/客户敏感词列表（中英文） |
| 视频分幕脚本（可选） | 各幕时长、镜头机位、关键事件时间戳与目标帧率（默认 30 fps CFR） |

### 输出契约（单任务目录结构）
```text
<pipeline_root>/
├── geometry.json                 # 唯一几何真相源（含模型提取锚点 + 显式人工微调记录）
├── maps/
│   ├── <floor_id>.pgm            # P5 二进制 trinary 栅格（像素仅含 0/205/254）
│   ├── <floor_id>.yaml           # ROS 2 map_server 配置（free_thresh: 0.196）
│   ├── <floor_id>_preview.png    # 带代价地图与路点标注的审图预览
│   └── waypoints.json            # 统一坐标系与浮点容差对齐的路点表
├── <2d_demo>.html                # 离线单文件 2D SLAM/Nav2 交互页（原生 5 cm RLE）
├── <3d_demo>.html                # 离线单文件 3D 全息交互页（原生 5 cm RLE + 可信自检接口）
├── <demo_video>.mp4              # 1920x1080 30fps CFR H.264/AAC（TP <= -1.0 dBTP）
├── scripts/                      # 全部归档脚本与一键复现入口（严禁依赖 /tmp）
└── qa-report.md                  # 自动化质检门禁报告（必须 ALL PASS）
```

---

## 三、4 段标准流水线

### 阶段 1 · 场景解析与几何规范化（Model → `geometry.json`）
1. 解析原始模型锚点，建立清晰的模型坐标 → ROS ENU（`+X` 东、`+Y` 北、`+Z` 上）变换公式；
2. 将所有人工补丁（墙厚、门洞净宽、电梯井跨层对齐坐标等）显式记录进 `geometry.json` 的 `manual_adjustments` 字段，确保可审计与可复现；
3. 像素换算统一加 `+1e-9` 浮点容差：
   - `col = floor((x_ros - origin_x) / res + 1e-9)`
   - `row = (height - 1) - floor((y_ros - origin_y) / res + 1e-9)`

### 阶段 2 · ROS 2 5 cm 栅格建图与安全路径规划（`geometry.json` → `maps/`）
1. 以原生分辨率（默认 `0.05 m/px`）栅格化为 P5 二进制 PGM，像素严格限定为 trinary 三值：`0`（occupied）、`205`（unknown）、`254`（free）；
2. YAML 必须写 `mode: trinary`、`negate: 0`、`occupied_thresh: 0.65`、**`free_thresh: 0.196`**（原因：Nav2 `map_io.cpp` 对像素 `205` 计算占据概率 `(255-205)/255 = 0.19608`；若误写 `0.25`，会导致 `205` 被误判为 Free）；
3. 路径规划与平滑必须执行**精确欧氏距离变换（EDT）**，禁止 8 邻域斜穿障碍夹角；
4. **平滑与重采样之后**，必须在 5 cm 原始栅格上逐点及逐段中点复检最小障碍距离 `>= robot_radius + safety_margin`（如 `0.27 m`）；若平滑导致贴障，自动收紧或回退至无碰撞 A* 折线重采样；
5. **规划失败兜底红线**：起点/终点非法或通道受阻时，严格返回空路径 `[]` 并在界面明确报错，**严禁回退为 `[start, goal]` 穿墙直线**。

### 阶段 3 · 2D / 3D 同源离线可视化（`maps/` → 2D & 3D HTML）
1. **严禁降采样**：2D 与 3D 页面均直接内嵌同一份 5 cm 栅格的 RLE 压缩数据，解码后与 `.pgm` 逐格差异必须为 `0`；
2. 3D 墙体几何通过对 5 cm 占据栅格执行贪心最大矩形合并（`merge_rects`）生成，兼顾 5 cm 精度与低 DrawCall；
3. 内联全部前端依赖（如 `three.min.js`、`OrbitControls.js`），确保 `file://` 离线打开 `0 console error`、`0 pageerror`、`0 外部请求`；
4. 3D 页面必须暴露可信自检接口 `window.__DEMO__.checkPathIntegrity()`，真实读取渲染态机器人 mesh 世界坐标（`robotGroup.getWorldPosition`）计算与激活路径的偏差，同时实测全路线在 5 cm 静态栅格与动态障碍上的最小距离及失败返回空路径行为；
5. 若需对外脱敏，在装配阶段扫描自研语料（排除第三方库常量），确保禁用词 `0` 命中。

### 阶段 4 · 确定性逐帧出片与音频真峰值限幅（3D HTML → MP4）
1. 使用 Playwright 注入虚拟时钟（劫持 `performance.now` / `requestAnimationFrame`），按固定帧间隔（如 `33.3333 ms`）确定性步进渲染各幕并经管道送入 `ffmpeg`；
2. 音轨封装必须采用**两遍 EBU R128 响度归一化**（`loudnorm=I=-16:TP=-2.0:LRA=11:linear=true`）+ **4× 过采样砖墙真峰值限幅**（`aresample=192000,alimiter=limit=0.794:attack=3:release=40:level=disabled,aresample=48000`，注意 ffmpeg `alimiter` 的 `limit` 必须传线性幅值如 `0.794 = -2.0 dBFS`，不可传 dB 字符串），为 AAC 编码预留采样间峰值余量；
3. 最终 MP4 必须通过 `ffmpeg -af ebur128=peak=true` 实测真峰值 **`<= -1.0 dBTP`**，且音画时长差 **`<= 0.05 s`**。

---

## 四、关键避坑红线

1. **禁止 3D 降采样**：20 cm 降采样会吞掉窄障碍物（导致 3D 看似畅通、5 cm 真图实际贴障碰撞）；
2. **禁止 `free_thresh: 0.25`**：trinary `205` 必须配 `free_thresh: 0.196`；
3. **禁止规划失败回退直线**：无解必须返回 `[]` 并提示用户；
4. **禁止“自己比自己”的伪自检**：`checkPathIntegrity()` 必须读取真实 Three.js 场景树中机器人世界坐标与 5 cm 距离场；
5. **禁止单遍 `loudnorm` 直接出片**：单遍动态 `loudnorm` 经 AAC 压缩后极易超过 `0 dBTP` 削波，必须两遍线性 + `alimiter`；
6. **禁止将核心脚本遗留在 `/tmp`**：所有生成、渲染与质检脚本必须归档至项目 `scripts/` 并支持一键复现。

---

## 五、自动化质检门禁命令

使用本 Skill 附带的通用参数化门禁脚本 `scripts/qa_gate.py` 执行全量验收：

```bash
python3 scripts/qa_gate.py \
  --maps-dir <pipeline_root>/maps \
  --html-2d <pipeline_root>/<2d_demo>.html \
  --html-3d <pipeline_root>/<3d_demo>.html \
  --video-mp4 <pipeline_root>/<demo_video>.mp4 \
  --report-md <pipeline_root>/qa-report.md \
  --min-clearance 0.27 \
  --max-free-thresh 0.196 \
  --max-true-peak -1.0 \
  --max-av-delta 0.05
```

也可通过 `--config qa_config.json` 传入自定义脱敏词表、分辨率与帧率要求。任一项门禁未通过时脚本返回非零退出码，**必须修复并重跑至 `ALL PASS` 方可交付**。
