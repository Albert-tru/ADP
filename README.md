# ADP — Autonomous Driving Data Pipeline

ADP 是一个面向智驾系统软件岗位的工程项目，用 C++、ROS 2、DDS 和 MCAP 实现多传感器数据的模拟、传输、异步记录、回放、时间同步与质量分析。

它不是一个简单的 ROS 2 发布订阅 Demo。项目要回答的是：当车辆在路上出现误刹、漏检、传感器停发等偶发问题时，如何把现场数据可靠地记录下来，并在实验室按原始时间关系重新播放，从而复现和定位问题。

> 当前状态：浏览器 MVP 继续作为 Viewer 和系统语义验证；C++ 本地闭环已覆盖真实 Payload、预分配 Buffer Pool、独立 AsyncRecorder、磁盘原子 Chunk、恢复与 Manifest、索引回放、倍速调度、CRC校验、故障注入和近似时间同步。ROS 2 / DDS、标准 MCAP和浏览器实时桥接仍在后续阶段。

## 0. C++ 主工程

C++ 代码位于 `cpp/`，浏览器 Demo 保持原样，不承担生产数据链路职责。

```text
cpp/
├── include/adp/common/       # FrameEnvelope、CRC32、SensorClock
├── include/adp/simulator/    # Camera/LiDAR/IMU Payload 生成接口
├── include/adp/recorder/     # Buffer Pool、Ring Buffer、AsyncRecorder
├── include/adp/storage/      # FrameCodec、内存/磁盘Chunk、原子提交与恢复
├── include/adp/replay/       # K路归并、Seek、倍速/暂停/调度器
├── include/adp/synchronizer/ # Camera基准近似时间同步
├── src/                      # C++ 核心实现
├── apps/adp_simulator.cpp    # 生成→队列→Chunk→回放→同步闭环
└── tests/core_tests.cpp      # 无第三方依赖的核心测试
```

Linux或已经配置编译器的开发环境中执行：

```bash
cmake -S . -B build -DADP_BUILD_TESTS=ON
cmake --build build --parallel
ctest --test-dir build --output-on-failure
./build/cpp/adp_simulator --duration-ms 1000 --output-dir adp_recording
./build/cpp/adp_simulator --duration-ms 1000 --replay-speed 4 \
  --lidar-clock-fault --dds-drop --payload-corruption --imu-stop
./build/cpp/adp_simulator --duration-ms 3000 --writer-delay-ms 20
```

当前C++里程碑先把不依赖中间件的主干跑通：`Payload → Buffer Pool → AsyncRecorder → 磁盘Chunk → Indexed Replay → Replay Scheduler → Synchronizer`。磁盘层使用自定义`.adpc`格式验证原子提交、恢复、字节边界和索引算法，并明确不冒充标准MCAP；后续由MCAP适配器替换该层。ROS 2也只放在外层Publisher/Subscriber适配器中，不侵入Payload生成器、Recorder和回放算法。

> 当前Windows工作区没有安装CMake或C++编译器，因此新增C++代码只完成了源码、CMake引用和结构一致性检查，尚未在本机产生可执行文件。首次进入ROS 2 Linux环境时必须先完成编译、CTest和Sanitizer验证，再把结果作为性能或稳定性结论。

## 0.1 运行浏览器 MVP Demo

### 启动

本 Demo 不依赖第三方 npm 包，只需要 Node.js 18+：

```bash
npm start
```

打开：

```text
http://127.0.0.1:4173
```

运行测试与语法检查：

```bash
npm test
npm run check
```

### 当前 MVP 已实现

- Camera 30 Hz 的 640×360 RGB8（691,200 B/帧）、LiDAR 10 Hz 的 12,000 点 XYZI float32（192,000 B/帧）、IMU 100 Hz 的 37×float64（296 B/帧）真实二进制 Payload；
- 统一 `FrameEnvelope`：Schema、Topic、Sequence、纳秒传感器时间、故障位、Descriptor、真实 Payload 和 CRC32；
- 可复现的 Offset、累积 Drift、Jitter 时钟模型，以及 DDS 延迟和随机丢包行为模拟；
- 预分配 Buffer Pool 生命周期：`FREE → GENERATING → QUEUED → WRITING → RECYCLED`；
- 固定槽位、按 Topic、按真实 `payload.byteLength` 限容的 Ring Buffer；
- 独立 Writer 字节预算、约 8 MB Chunk、Chunk/Message 索引和 256 MB 有界 Chunk Store；
- 基于每 Topic Cursor 与小顶堆 K 路归并的流式回放，支持倍速、暂停和索引跳转；
- 写入前单字节篡改与回放 CRC32 校验，可证明 Payload 是否一致；
- Camera 从 RGB Payload 生成 `ImageData`，LiDAR 从 XYZI Payload 渲染，IMU 从二进制字段解码绘图；
- Camera 基准的近似时间同步，以及磁盘拥堵、DDS 丢包、真实时钟漂移、Payload 篡改、IMU 停发五类故障注入；
- 19 项核心与端到端自动测试。

### Demo 操作路径

1. 页面打开后自动进行实时采集和内存录制；
2. 点击“磁盘拥堵”，观察 Writer 下降到 20 MB/s、队列水位上升及 Queue 丢包；
3. 关闭拥堵，观察积压逐步被消化；
4. 点击“时钟漂移”，观察 LiDAR 的 Offset 与 Drift 随时间扩大，同步成功率下降；
5. 点击“Payload 篡改”并继续录制数秒，每秒会翻转一帧 Camera 的一个字节；
6. 点击“回放录制”，观察 Chunk 索引回放与 `CRC FAIL`；
7. 调整 0.5x、1x、2x、4x 倍速，或拖动时间轴执行索引跳转；
8. 点击“返回实时采集”继续生成数据。

### MVP 能力边界

当前 MVP 是**可交互的系统语义验证**，不是最终车端实现：

- 浏览器内的消息调度模拟 ROS 2 / DDS 行为，但还没有真实跨进程传输；
- Chunk Store、ChunkIndex 和 MessageIndex 已执行真实字节复制、偏移定位和 CRC 校验，但仍是内存实现，尚未生成标准 `.mcap` 文件；
- Payload 已是真实 `Uint8Array` / `Float32Array` / `Float64Array`，Viewer 直接从 Payload 解码，不再使用逻辑大小或另造展示数据；
- 256 MB 是 Demo 的内存存储上限，旧 Chunk 会被淘汰；这不是崩溃恢复或磁盘持久化；
- 性能数字反映浏览器 JavaScript 实现，只用于验证数据路径和相对行为，不能作为 C++ / ROS 2 生产 Benchmark 结论。

这一步的作用是先验证产品闭环、状态机、指标口径和 Demo 交互；下一步再逐层把模拟适配器替换成 C++、ROS 2/DDS 和 MCAP，同时保持上层数据契约与验收方式不变。

## 1. 项目目标

完成以下闭环：

```text
Sensor Simulator
  → ROS 2 / DDS
  → Async Recorder
  → MCAP
  → Replay Scheduler
  → 原始 Topic + /clock
  → Multi-sensor Synchronizer
  → Viewer / Validator / Report
```

系统需要具备：

- 模拟 Camera、LiDAR、IMU 的频率、数据量、时间戳与异常行为；
- 通过 ROS 2 / DDS 完成多 Topic 跨进程传输；
- 使用按 Topic、按字节限容的有界队列解耦接收与写盘；
- 将序列化消息异步写入 MCAP，并支持文件切分与异常恢复；
- 对大文件进行流式读取和 K 路归并，支持倍速、暂停和时间跳转；
- 使用 `/clock` 和 `use_sim_time` 保持下游仿真时间一致；
- 对多频率传感器执行近似时间同步，处理迟到、乱序和超时；
- 分层统计丢包、延迟、队列水位、回放误差和同步误差；
- 通过故障注入、ASAN、LSan、TSAN 和 Benchmark 证明稳定性。

## 2. 项目边界

### 第一版会做

- Camera 30 Hz、LiDAR 10 Hz、IMU 100 Hz 的可配置模拟；
- ROS 2 Topic、DDS QoS 与跨进程通信；
- 自研 Recorder 管理层、有界队列和异步 Writer；
- 基于 MCAP C++ 库的数据存储与索引；
- 流式 Replay、K 路归并、倍速、暂停、跳转和 `/clock`；
- 近似时间同步与数据质量分析；
- 完整故障复现 Demo 和自动验收报告。

### 第一版不做

- 不训练感知模型，不接入真实车辆；
- 不自研 DDS 或 MCAP 文件格式；
- 不把自研共享内存 IPC 作为主链路；
- 不先做复杂 Web 管理平台；
- 不为了“无锁”而直接实现高风险的 MPMC 队列。

## 3. 系统架构

### 3.1 在线录制链路

```text
Camera / LiDAR / IMU Simulator
          │ ROS 2 publish
          ▼
      RMW / DDS
          │ 共享内存或 UDP
          ▼
 Recorder Subscription Callback     ← 快路径：接收、打点、入队
          ▼
 Per-topic Bounded Ring Buffer       ← 按字节限容、统计水位与丢弃
          ▼
       Writer Worker                 ← 慢路径：批量、Chunk、顺序写
          ▼
         MCAP + manifest + metrics
```

Recorder 使用生产者—消费者模型，不是为了盲目增加线程，而是为了隔离磁盘尾延迟。ROS 2 回调只负责快速接收和入队；Writer 独立组织 Chunk 并写盘。短时抖动由队列吸收，长期输入大于输出时则按策略丢弃并留下可观测记录，避免内存无限增长直至 OOM。

### 3.2 离线回放与同步链路

```text
MCAP Chunk / Index
       ▼
Per-topic Stream Cursor
       ▼
K-way Merge Heap
       ▼
Replay Scheduler ──→ /clock
       │
       ├──→ /sensor/camera
       ├──→ /sensor/lidar
       └──→ /sensor/imu
                    ▼
          Approximate Synchronizer
                    ▼
            Viewer / Validator
```

Replay 调度器解决“下一条消息什么时候发布”；Synchronizer 解决“哪些 Camera、LiDAR、IMU 消息属于同一组观测”。二者职责不同，不能混在一起。

## 4. 数据设计

项目明确区分三类格式：

| 数据 | ROS 2 运行时格式 | MCAP 主存储 | Demo 展示/导出 |
|---|---|---|---|
| Camera | `sensor_msgs/Image` 或 `CameraPacket` | 序列化逐帧图像消息 | 连续画面；可导出 MP4 |
| LiDAR | `sensor_msgs/PointCloud2` 或 `LidarPacket` | 序列化二进制点云消息 | RViz/Viewer 三维点云；可导出 PCD/PLY |
| IMU | `sensor_msgs/Imu` 或 `ImuPacket` | 原始高频采样消息 | 三轴曲线；可导出 CSV |

每类消息统一携带或关联以下元数据：

```text
sensor_id
sequence
sensor_timestamp_ns
publish_monotonic_ns
fault_flags
payload_size
payload_crc32
```

### 为什么 Camera 不直接存 MP4

主存储采用逐帧消息，是因为它能保留每帧独立时间戳，支持精确跳转、丢帧检测和逐帧 CRC 校验。MP4/H.264 存在 GOP 与帧间依赖，更适合作为人工浏览的派生文件，而不是第一版的事实数据源。

### 为什么点云不直接存大量 PCD 文件

MCAP 能统一保存 Topic、Schema、时间戳和索引，避免大量小文件及跨传感器时间关系散落在文件名中。PCD/PLY 只用于导出指定帧或时间段。

## 5. 核心模块

### Sensor Simulator

- 按绝对目标时刻发布，避免固定 `sleep` 的累计漂移；
- 预生成并复用 Payload，避免造随机数据污染通信 Benchmark；
- 模拟 Offset、Drift、Jitter、时间戳回跳；
- 注入延迟、丢帧、停发和突发大 Payload；
- 固定随机种子，保证故障场景可重复。

### Recorder

- 泛型订阅优先直接接收序列化字节；
- 每个 Topic 独立有界队列，避免 Camera 阻塞 IMU；
- 同时限制消息条数和 Payload 总字节；
- 回调使用非阻塞 `try_push()`，不在 Executor 中做慢操作；
- 单 Writer 对一个 MCAP 文件顺序追加；
- 支持批量写、文件切分、磁盘满降级和优雅关闭。

### MCAP Storage

- Message 是单条传感器消息；
- Chunk 是多条 Message 的压缩、校验和恢复单位；
- ChunkIndex 用于定位时间范围和文件偏移；
- MessageIndex 用于定位 Chunk 内的目标消息；
- Summary/Footer 支持快速时间跳转；
- 异常退出后扫描完整 Chunk 重建索引。

### Replay Scheduler

- 每个 Topic 按 Chunk 流式读取；
- 使用小顶堆做 K 路归并，不把整个文件加载到内存；
- 支持按 `log_time` 复现真实到达顺序，或按传感器时间恢复采集顺序；
- 使用 `steady_clock + sleep_until` 控制等待；
- 支持 0.5x、1x、2x、暂停、恢复、跳转、循环和 Topic 过滤；
- 发布原始 Topic 和 `/clock`，下游代码无需修改。

### Multi-sensor Synchronizer

- 为每个 Topic 维护按传感器时间排序的短队列；
- 以 Camera 或 LiDAR 为基准流；
- 在同步窗口内寻找最接近的候选消息；
- 处理迟到、乱序、超时、重复和不可再匹配的旧消息；
- 输出同步组合及组内时间差；
- 以 `message_filters::ApproximateTime` 作为基线，对比自定义策略。

### Monitor / Validator

- Monitor 只消费轻量指标，不额外订阅大 Payload；
- 使用 sequence 区分 DDS/传输层丢包与 Recorder 队列丢包；
- 使用 CRC 验证录制前后、回放前后的 Payload 一致性；
- 统计发布、接收、入队、落盘、回放数量；
- 统计传输、排队、写入、调度和同步误差的 P50/P95/P99。

## 6. Demo 设计：故障复现工作台

最终 Demo 不是只展示 Topic 正在发布，而是展示完整的“记录—异常—回放—同步—验证”闭环。

### 6.1 Demo 界面

同屏展示：

1. Camera 实时或回放画面，叠加 sequence、传感器时间和 CRC 状态；
2. LiDAR 三维点云、点数、帧号和同步状态；
3. IMU 三轴加速度、角速度和采样间隔曲线；
4. 多传感器全局时间轴、同步窗口和当前组合；
5. 发布、接收、入队、落盘和回放计数；
6. DDS 层丢包、队列层丢包和队列字节水位；
7. 回放倍速、暂停、恢复、跳转和 Topic 过滤；
8. 同步成功率、组内时间差和 P99 同步误差。

### 6.2 Demo 场景

#### 场景 A：正常闭环

录制 60 秒多传感器数据，停止模拟器后从 MCAP 以 1x 回放，验证消息数量、顺序、CRC 和时间关系。

#### 场景 B：磁盘拥堵

人为限制 Writer 或磁盘速度，展示队列水位上涨、满队列策略触发以及 RSS 保持有界；恢复写速后观察积压被消化。

#### 场景 C：传感器时间异常

注入 Offset、Drift、Jitter 和时间戳回跳，对比原始时间、归一化时间、同步匹配率和同步误差。

#### 场景 D：消息异常复现

注入 Camera 延迟、LiDAR 丢帧、IMU 停发；完成录制后跳转到故障前 5 秒回放，证明同样异常能够再次出现。

#### 场景 E：回放控制

演示 0.5x、1x、2x、暂停、恢复、循环、Topic 过滤和按时间索引跳转；下游同步器与 Viewer 不修改代码。

#### 场景 F：崩溃恢复

录制过程中强制终止 Recorder，扫描完整 Chunk 并重建索引，展示可恢复时间范围及最后未完成 Chunk 的损失边界。

#### 场景 G：同步策略对比

对比最近邻、固定窗口、等待迟到消息和 `message_filters` 基线，同屏展示匹配率、P99 同步误差和额外等待延迟。

### 6.3 Demo 自动验收报告

每次演示输出：

```text
录制时长
各 Topic 预期/发布/接收/写入/回放数量
MCAP 文件大小与压缩率
Payload CRC 失败数
DDS/传输层丢包数
Recorder 队列层丢包数
各 Topic 队列最高字节水位
写入吞吐与 P99 延迟
回放调度误差 P99
同步成功率与同步误差 P99
故障是否成功复现
崩溃后可恢复时间范围
```

验收阈值根据测试环境配置，不预先填写没有实测依据的性能数字。

## 7. 阶段性执行计划

### Phase 0：环境与最小验证

**任务**

- 准备原生 Linux、ROS 2、CMake、gtest 和 MCAP C++ 环境；
- 跑通最小 Publisher/Subscriber；
- 跑通最小 MCAP 写入、读取和按时间查询。

**交付与验收**

- 环境安装文档；
- `Hello Topic` 可通信；
- 能写入并读回一条 MCAP 消息。

### Phase 1：数据模型与传感器模拟

**任务**

- 定义 Camera、LiDAR、IMU 消息及公共元数据；
- 实现多频率调度、Payload 生成与复用；
- 实现传感器时钟模型与故障注入；
- 输出数据字典和 Topic/QoS 配置。

**交付与验收**

- 三类 Topic 稳定运行；
- 频率误差、帧间隔和故障事件可统计；
- 固定随机种子可复现同一异常序列。

### Phase 2：Recorder 与 MCAP

**任务**

- 实现 `RecordItem`、按 Topic 的有界 Ring Buffer；
- 实现快速订阅回调与异步 Writer；
- 接入 MCAP Chunk、索引、压缩和文件切分；
- 输出 manifest 与 metrics。

**交付与验收**

- 正常负载下消息可完整录制；
- 限速场景下内存保持有界；
- 能区分 DDS/传输层与队列层丢包；
- 可安全停止并排空队列。

### Phase 3：Replay 调度器

**任务**

- 实现 Chunk 流式读取、Topic Cursor 和 K 路归并；
- 实现倍速、暂停、恢复、跳转和 Topic 过滤；
- 发布原 Topic 与 `/clock`；
- 实现回放保真度验证。

**交付与验收**

- 大文件回放内存不随文件总大小线性增长；
- 0.5x、1x、2x 可运行；
- 跳转后的首条消息正确；
- 消息数量与 Payload CRC 可对齐。

### Phase 4：多传感器 Synchronizer

**任务**

- 实现每 Topic 有序短队列；
- 实现近似时间窗口匹配；
- 处理迟到、乱序、超时和不可匹配消息；
- 与 `message_filters` 基线对比。

**交付与验收**

- 输出同步组合及时间差；
- 自动统计匹配率、超时数和 P99 同步误差；
- 不同策略可通过配置切换。

### Phase 5：质量分析、测试与 Benchmark

**任务**

- 完成数据完整性、时间质量、回放保真度和同步质量分析；
- 增加单元测试、端到端集成测试和故障注入；
- 使用 ASAN/LSan/TSAN 验证内存与并发安全；
- 完成通信、队列、Chunk、压缩和同步策略对照实验。

**交付与验收**

- 自动生成原始指标和分析报告；
- 并发压力测试无未解决的数据竞争；
- 每项优化均有可复现的前后对照数据。

### Phase 6：完整 Demo 与面试材料

**任务**

- 完成 Viewer、控制面板和一键 Launch；
- 串联 7 个 Demo 场景；
- 完成演示脚本、架构图、简历描述和高频问答；
- 录制演示视频并整理最终 Benchmark 报告。

**交付与验收**

- 一条命令启动完整系统；
- 能现场复现已录制故障；
- 自动报告能够解释数据在哪里丢、系统慢在哪里、同步误差有多大。

## 8. 建议代码目录

```text
adp/
├── adp_msgs/             # 自定义消息与数据契约
├── common/               # 时间、配置、指标等公共代码
├── sensor_simulator/     # Camera/LiDAR/IMU 模拟与故障注入
├── recorder/             # 订阅、有界队列和异步 Writer
├── storage/              # MCAP 封装、文件切分与恢复
├── replay/               # Reader、K 路归并与调度器
├── synchronizer/         # 多传感器近似时间同步
├── monitor/              # 指标聚合与自动报告
├── demo_viewer/          # 图像、点云、曲线、时间轴与控制
├── config/               # Sensor/QoS/Recorder/Replay/Sync 配置
├── launch/               # ROS 2 Launch 文件
├── tests/                # 单元、集成、故障和 Sanitizer 测试
├── benchmarks/           # 性能实验和原始数据
└── docs/                 # 学习、设计、决策、问题和面试文档
```

## 9. 关键技术取舍

- ROS 2 负责应用抽象，DDS 负责发现、序列化、传输和 QoS；
- 主通信链路优先使用 DDS，自研共享内存 Ring Buffer 只作为扩展对照实验；
- Recorder 内部使用有界 Ring Buffer，但 Ring Buffer 不等于无锁队列；
- 队列按 Topic、按字节限容，避免大消息击穿内存预算；
- 一个 MCAP 文件保持单 Writer，避免破坏顺序追加；
- 录制阶段保留原始时序，不提前对齐或修改传感器数据；
- 回放支持 `log_time` 与传感器时间两种语义；
- 图片、视频、PCD、PLY、CSV 是派生展示格式，MCAP 才是事实数据源。

## 10. 项目亮点

1. 面向 Camera、LiDAR 和 IMU 建立完整数据契约，而不是只传随机字符串；
2. 自研异步 Recorder 管理层，实现按 Topic、按字节限容和分层丢包统计；
3. 基于 MCAP 索引完成大文件流式读取、时间跳转和异常恢复；
4. 使用 K 路归并和仿真时间实现可控、可验证的多 Topic 回放；
5. 显式处理 Offset、Drift、Jitter、迟到和乱序，量化同步质量；
6. 使用消息数量、sequence、CRC 和时间误差证明回放保真度；
7. 通过故障注入、ASAN/LSan/TSAN 和 Benchmark 证明系统稳定性；
8. 最终 Demo 展示完整故障复现闭环，而不是停留在 ROS 2 API 调用。

## 11. 文档计划

项目将同步维护：

- 项目总览与需求；
- C++ 并发、Linux IPC、ROS 2/DDS、时间系统和 MCAP 学习笔记；
- 系统架构、数据流、线程模型和数据契约；
- 各模块详细设计；
- 单元测试、故障注入与 Sanitizer 方案；
- Benchmark 方法、原始结果和分析报告；
- 每周进度、问题记录与架构决策记录；
- Demo 指南、简历描述和面试问答。

## 12. License

待确定。
