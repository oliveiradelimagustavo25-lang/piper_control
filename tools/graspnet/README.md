# GraspNet 外部工具

不依赖 ROS 的推理脚本：离线评估走 CLI，ROS 在线节点走 `--serve` 常驻模式。
`tools/COLCON_IGNORE` 将其排除出 colcon。

## 目录与来源

```text
third_party/graspnet-baseline/
  models/ utils/                  推理及其导入依赖，保留上游结构
  pointnet2/ knn/                  推理所需 Python 包装；原生扩展使用已有 Conda 环境
  LICENSE                         上游许可证
models/README.md                  权重来源和校验值
models/artifacts/                 本地权重，忽略
scripts/predict.py                JSON manifest → results.json + candidates/*.npz
runtime/graspnet_worker.hpp       C++ 监管器声明与请求目录分配（内联）
runtime/graspnet_worker.cpp       C++ 监管器实现（fork/exec、协议、超时、回收）
requirements.txt                 本机验证版本记录，非自动安装清单
```

来源为 `~/graspnet/graspnet-baseline`，上游基线 commit `280c215`。
保留模型导入所需的 Python 文件，原生扩展复用已有环境。模型内部文件名如 `loss.py`、
`label_generation.py` 仍是当前导入链的依赖，不按“仅推理”字面直接删除。
上游 LICENSE 随源码保留；使用范围见该文件。

`runtime/` 是纯 POSIX C++ 进程监管器，不是独立包。`my_robot_perception` 从该相对路径
编译私有静态库，不单独安装或导出。即使不使用 GraspNet，构建感知包时也要保留此目录，
但无需安装推理环境、模型或 GPU。无 GPU 回归见 [测试说明](../../test/README.md)。

## 使用已有环境

直接复用已安装依赖的 `graspnet` Conda 环境，不重新安装或编译 PointNet2/KNN。
本仓库只保留模型导入所需的 Python 包装；`pointnet2._ext` 与 `knn_pytorch`
由环境中的已安装扩展提供。

```bash
conda run -n graspnet python -c 'import torch, pointnet2._ext; from knn_pytorch import knn_pytorch; from graspnetAPI import GraspGroup; print(torch.__version__)'
```

本目录根部的 `requirements.txt` 仅记录已验证环境版本，不作为从零安装清单，
也不维护第二份上游训练依赖清单。若换新机器，应先按上游说明准备独立推理环境；
本目录不提供原生扩展源码或一键从零构建环境的功能。
权重来源及校验见 `models/README.md`。评估脚本使用系统 Python 的 numpy、PyYAML、
OpenCV；推理进程不依赖 rclpy 或 PyYAML。默认 `log/scenarios` 快照不随 Git 分发，
需使用已采集数据或通过 `--roots` 指定输入。

## 用法

从仓库根目录运行。默认通过 `conda run -n graspnet python` 启动模型，也可设置
`GRASPNET_PYTHON` 或 `--python /path/to/environment/bin/python`；不再硬编码本机解释器路径。

```bash
python3 test/graspnet_eval.py --limit 1 --inputs masked_random
python3 test/graspnet_eval.py
python3 test/graspnet_eval.py --inputs masked_random --collision-cloud masked
# 指定自备快照、模型和解释器
python3 test/graspnet_eval.py --roots /path/to/scenario_batches \
  --weights /path/to/checkpoint-rs.tar --python /path/to/graspnet/bin/python
```

`--roots` 指向包含批次目录的根，结构为 `ROOT/批次/场景运行/snapshots/001/`；
每份快照需 depth.npy、masks.png、objects.yaml、camera_info.yaml、transforms.yaml。
当前读取的是米制 float32 深度和类别编号图，不接受未转换的毫米 PNG。
没有这些输入时会明确报错，不把“没有样本”当成评估通过。

输出位于 `log/graspnet/<时间>/<模式>/`：manifest.json、results.json、predict.log、
candidates/*.npz；顶层为 summary.yaml / summary.md。模式子进程默认最多运行
1800 秒，可用 `--timeout` 修改；CUDA 初始化故障直接报告，不将全部 RuntimeError
当成 GPU 被其他程序占用并反复等待。

## 常驻 serve 模式（ROS 在线链路）

`grasp_candidate_publisher` 不再为每个请求启动 CLI，而是由 `GraspnetWorker`
（`runtime/graspnet_worker.cpp`）惰性启动**一个**常驻进程：

```bash
<python> tools/graspnet/scripts/predict.py --serve \
  --weights tools/graspnet/models/artifacts/checkpoint-rs.tar --top-k 5
```

- 协议：stdin 逐行 JSON 请求 `{"id": N, "input": manifest, "out": results.json,
  "proposals": proposals.txt, "log": predict.log}`；stdout 逐行回复 `OK id=N items=I
  errors=E elapsed_ms=.. load_ms=.. warmup_ms=..` 或 `ERR id=N detail=<单行原因>`。
  进入 `serve()` 后先把 fd1 复制成协议端、再把 stdout 指向 stderr。此后的推理输出只进日志；
  顶层依赖在此之前导入，若导入时向 stdout 打印内容，父进程可能按协议错误拒绝本次请求。
- 模型在第一个请求时加载，之后串行复用；`load_ms` 只在进程内首个请求非零（用
  `perf_counter` 包住 `load_model`），`warmup_ms` 只在首个成功点云时非零（包住两次预热
  前向加 `torch.cuda.synchronize()`）。`results.json` 的 `meta.warmup_forwards=2` 仍是
  原 CLI 兼容字段（首个成功点云上的预热次数），`meta.weights_sha256` 是**实际加载文件**
  的指纹，只在加载时算一次，不会被后续请求重读或在运行中被替换的权重文件误导。
- 父进程用 `socketpair` + `fork`/`execv` 直接启动，不经过 shell，路径含空格无需转义；
  单请求有界超时（节点参数 `request_timeout`，默认 60 s），节点关停时取消等待；
  超时、崩溃、断管、畸形回复、回包 id 不完整/不符、重复字段、超长（含换行）行或缺少
  可读 `proposals.txt` 时终止并回收子进程，该请求不发布候选，下一个请求重新冷启动。
- 日志：启动期（解释器/导入/exec 失败）写 `<work_root>/predict.log`，每次启动截断，
  单个文件不会无限增长；每个请求开始把 stdout/stderr 切到该请求自己的
  `<work_root>/<目录>/predict.log`，崩溃堆栈留在对应目录，随 `keep_work_dirs` 回收。
- 旧结果防护：`GraspnetWorker` 在发送前拒绝已存在的 `results.json`/`proposals.txt`，
  并在回复 `OK` 后检查 `proposals.txt` 可读；发布器只使用本次原子新建的空数字目录（已存在的
  目录/同名文件跳过且不删除），因此不会把上一轮或跨重启的候选贴上当前观测时间戳。
- 请求或 manifest 损坏时 Python 返回 `ERR`，推理异常时返回 `ERR` 后退出。在线父进程对
  任意 `ERR` 都回收子进程，下次请求重建。单个类别的输入错误仍记录在该项结果中，不影响其他有效项。
- 采样与候选：`sample()`/碰撞点云采样都用每项新建的 `np.random.default_rng(seed)`；
  推理路径上没有 torch 随机采样消费者（`sample_uniformly` 未启用），每个请求开始时仍按
  请求 seed 重置 `torch.manual_seed`/`torch.cuda.manual_seed_all`。
- V0.1 与 `86ef33f` 固定输入对照（RTX 3060 Laptop，单类和四类各 20 个请求）：
  `proposals.txt` 全部逐字节一致，100 项各阶段数组逐元素相等。原 CLI → 常驻稳态墙钟
  P50 单类 3000 → 171 ms、四类 3522 → 689 ms；另测单类冷启动 2682 ms。计时包含
  结果写出，不包含等帧和运动。两布局分拣均通过，但本轮未观察到完整任务加速。

兼容边界：

- CLI 形式（`--input/--out/--proposals`）保持不变，`test/graspnet_eval.py` 和回放继续用它；
  `--serve` 只从请求字段取路径，传入 `--input/--out` 会报错。
- 每个请求仍写 `<work_root>/<目录>/` 下的 manifest.json、depth.f32、labels.png、
  results.json、proposals.txt、predict.log 和 candidates/*.npz，`--capture-dir` 结构不变。
- 目录号与请求 seed 分开：目录是本次原子新建的纯数字目录（遇到已有目录/同名文件就跳过，
  不删除），manifest 的 seed 仍是请求序号；全新 capture 根下两者从 1 开始同步前进。
  清理只回收本节点本次运行创建的目录；`keep_work_dirs=0` 仍保留全部，失败请求也计数，
  长期断流不会无限积累。
- 首个点云的两次 warmup 前向、5 s 间隔、top_k、采样/碰撞/NMS/宽度过滤/排序、原始精度和
  传统降级链路都不变。`top_k` 小于 1 时发布器构造失败（不再静默按 1 工作）。

## 评估契约与指标

当前是 **类别掩码级** 对照，尚不是针对稳定 `object_id` 的实例级抓取评估。
同类多个物体共用一张类别掩码；实例请求和 Piper 执行将在后续 ROS 适配阶段验证。

输入为 `params + items[]` 的 JSON manifest，包含米制深度、类别图、内参、
`M(base←camera_optical)` 和仿真目标中心。网络输入独立选择
`scene_random / masked_random / masked_voxel`；碰撞点云独立选择 `scene / masked`。
scene 模式保留可见场景点（按上限采样），不代表重建了不可见部分。

schema v2 分别报告两个阶段：

- `after_nms`：场景碰撞过滤 + 正确接收 NMS 返回值，尚未过滤宽度。
- `width_filtered`：在上一阶段上保留 `0 < width <= width_max`，默认上限 0.07 m。
  它表示宽度符合当前阈值，不意味着已完成 Piper 几何标定或可执行性验证。

每个阶段分别计算目标归属、Top-10、宽度、depth 和 approach 分布。
`top1/top5` 仅检查模型抓取参考点到真值中心的三轴距离是否在指定容差内，
是粗略的空间归属代理指标，不代表接触质量、稳定实例关联或抓取成功。
参考点不叫 Piper TCP，不对 width 盲目除以 1.2，不用 depth 推导通用执行规则。

汇总列出总数、有效数、错误数和无候选数；错误项对 top1/top5 按 0 计入分母，
避免丢弃错误使结果变好。发现阶段按最小有效类别像素跳过的项单独统计，
因此这些指标仍是“目标类别可见”条件下的评估，不代表系统整体识别成功率。

计时分为 cloud / forward / post，首次两次预热不计入 forward；模型加载和候选文件
写入不计入这些时间。采样种子由全局 seed 与 item ID 派生，不受 --limit 或遍历顺序影响；
保留种子和版本可重放采样，但不承诺所有 GPU 扩展逐位确定。

## 原始候选与回放

results.json 保存每阶段 Top-10 的完整 base 系旋转矩阵、模型参考点、接近方向、
width、height、depth、score，不进行人为的小数位截断。
每项的 `candidate_arrays` 指向 NPZ，完整保存 `raw / after_collision / after_nms /
width_filtered` 的原生精度数组和 `base_from_camera` 变换。
数组沿用 GraspNet 的 17 列布局：score、width、height、depth、旋转矩阵 9 项、
translation 3 项、模型 object_id（不等于项目实例 ID）。Piper TCP 映射仍需另行标定。
旧 schema 的报告保留供参考，但不能与 v2 的去重、宽度过滤后结果混用。
