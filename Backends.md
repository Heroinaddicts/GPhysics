# 物理后端选择、精度和生命周期

## 在世界创建时确定后端

[公开头](GPhysics.h) 定义 `PhysicsBackend::Jolt`、`PhysicsBackend::PhysX` 和 `DefaultPhysicsBackend`。项目配置、进程参数及其优先级由调用方解析。世界初始化、网格几何烹制、产物格式、产物烹制和恢复省略后端参数时，macOS 选用 Jolt，其他平台包括 iOS 选用 PhysX CPU。显式选项优先。若平台默认后端在构建时被裁剪，调用方须显式选择已编入的后端，否则调用失败，格式号返回 0。

```cpp
#include "GPhysics.h"

struct Simulation {
    // 成员按声明顺序的逆序释放，缓存要比借用它的世界活得久。
    GPhysics::MeshCookCache cache;
    GPhysics::World world;

    bool Open(GPhysics::PhysicsBackend backend, std::string &error) {
        return world.Initialize(error, &cache, backend);
    }
};
```

1. 只需列举编译时能力时调用 `IsBackendAvailable(backend)`。这个重载不初始化 SDK。需要在加载前诊断时，调用 `IsBackendAvailable(backend, error)` 创建并释放一个真实的空世界。直接创建正式世界时可省去探测，检查 `Initialize` 的返回值即可。
2. 非法枚举、未编入的后端、SDK 或物理场景初始化失败均返回 `false` 并填写原因。初次失败后世界和未绑定缓存可以重试。成功后重复传入同一后端和同一缓存会保留已有刚体。改传后端或缓存会失败，旧世界仍可用。
3. 修改配置后，在下次重新加载时使用新的世界和缓存。旧世界和新世界可在同一进程并存。切换不迁移速度、休眠状态、接触或 SDK 对象。两种求解器的积分和接触容差各自独立，不能假定跨后端逐帧数值相同。
4. 世界、外部缓存及恢复后的网格由其所属线程调用。单个世界不能同时步进、查询或修改。只读输入的独立烹制作业可以并发执行，作业需要各自的输出和错误字符串。

[公共分派](Backend.cpp) 只查找编入的函数表。SDK 资源在选中的后端内按需创建。Jolt 保留原有双精度构建和生命周期计数。[PhysX 上下文](PhysX/PxWorld.cpp) 由世界、烹制作业和原生网格共同持有。最后一个持有者释放 SDK 后才允许下次创建。

## 运动学目标与速度回读

对允许运动的运动学刚体，`SetPose(key, pose, true, seconds)` 以正时长提交目标。每次成功步进后，`GetBodyState` 给出该步的世界空间线速度（米/秒）和角速度（弧度/秒）。到达目标的那一步仍可读到速度。若末段不足一步，速度按剩余位移和转角除以本步时长计算。下一步未收到新指令时，刚体停在目标处，两个速度都为零。

连续提交目标从当前位姿继续。显式 `SetVelocity` 取代目标并持续驱动，传入两个零向量可以立即停止。传送会取消目标运动，保留显式速度。移除或替换刚体时旧目标随之失效。

## 网格和缓存

- 使用同一个后端参数调用 `MeshArtifactFormat(backend)`、`CookMeshGeometry(input, convex, geometry, error, backend)`、`CookMeshArtifact(input, convex, bytes, error, backend)` 和 `CookedMesh::Restore(bytes, convex, error, backend)`。烹制不需要世界。格式号为 0 表示不存在该后端，不能用作可加载的缓存版本。
- [PhysX 网格](PhysX/Mesh.cpp) 使用第 2 版产物标识。三角网格保留所有边参与接触计算，避免浅折角两侧的面都无法支撑胶囊时丢失公共边。此设置会增加网格接触计算量。格式号包含版本，调用方须按新格式重新烹制。恢复前检查后端版本及目标、负载长度、网格类型、校验和与关键计数，读取后检查流是否完整。原生产物用于可信构建缓存。烹制失败保留原字节，恢复失败保留此前的有效网格。错误的后端、形状种类或缩放会使挂接失败，不尝试其他后端或近似几何。
- `Shape::Mesh` 和 `Shape::PreparedMesh` 只借用到 `PutBody` 返回。挂接成功后各刚体持有自己的原生形状引用。三角网格仅支持静态或运动学非触发体。预烹制三角网格要求近似等幅缩放且不翻转绕序。PhysX 凸包按轴反射符号复用镜像几何，绝对缩放值交给原生形状。
- 未预烹制的网格按原始顶点位模式、索引次序及凸包选项精确比对。外部 `MeshCookCache` 第一次成功初始化后绑定后端。其预算默认 32 MiB。PhysX 的保留量按比较数据和原生负载等估算，统计值不能直接当作进程实际物理内存。

## PhysX CPU 场景与大世界

[场景步进](PhysX/Simulation.cpp) 保存双精度世界点，局部几何和求解使用单精度。每步用运动范围合并可能相互作用的移动刚体，按组选择对齐到 32 米网格的双精度原点。每个刚体只在一个场景内步进。跨多个场景的静态几何复用形状，在需要的局部场景中各有一个代理。跨区先更新归属，再模拟和回写。相距很远的独立移动区域可以同时工作。

- 过滤要求双方的层和掩码匹配。普通接触至少有一方是动态刚体。锁定六个自由度后仍保留原运动类型的事件语义。连续动态体对实体启用 CCD。
- PhysX CPU 场景采用时间高斯–赛德尔求解器（TGS）。它在子步内处理摩擦，减少短距离滑动停止后旧摩擦锚点造成的反向位移，同时保留斜面静摩擦。与 PGS 相比，步进后的速度、接触和位置可能变化。
- 触发叶请求原生接触流并关闭接触求解，保留法线、接触点和持续通知。事件按碰撞体编号组织，法线从较小编号指向较大编号。休眠期间没有新回调时保留接触，不凭空发出退出。移除、替换或触发属性变化在下一步按碰撞体对结算。
- [几何查询](PhysX/Queries.cpp) 使用当前世界位姿而不依赖模拟场景归属。登记和传送后可以立即查询。远程射线按每个目标的包围盒缩短局部查询区间。扫掠排除擦边后会复查同一网格内的其他候选三角面。详见[独立形状查询](ShapeQueries.md)。
- 本实现逐叶筛选空间查询。每步重算运动范围，多个局部场景会增加静态代理和分组开销。大片相互连通的运动组仍共用一个单精度求解空间。巨型单个形状的局部浮点数据、极高速单步位移和高密度场景需要按实际内容另行验证。跨距离测试验证的是明确的场景与误差上限。

## 构建和独立复验

[根构建](CMakeLists.txt) 默认打开 `GPHYSICS_ENABLE_JOLT` 和 `GPHYSICS_ENABLE_PHYSX`。两项全关在配置时失败。两个后端均静态链接，公开头不包含 SDK 类型。PhysX 使用 CPU，无需 CUDA。源码提交和下载校验值见 [PhysX 构建](PhysX/CMakeLists.txt)。Windows ARM64 采用 SDK 标量路径，并在构建目录为其二进制平台表增加独立标识 `WA64`。不改 SDK 源目录。本地离线目录应来自同一锁定提交，本地路径覆盖会绕过下载校验。

从 GPhysics 根目录执行以下命令。多配置生成器在构建时指定 `--config Release`，测试时指定 `-C Release`。

```sh
cmake -S . -B /tmp/gphysics-dual -G Ninja -DCMAKE_BUILD_TYPE=Release -DGPHYSICS_BUILD_TESTS=ON
cmake --build /tmp/gphysics-dual --parallel 4
ctest --test-dir /tmp/gphysics-dual --output-on-failure
```

分别换用独立构建目录并追加 `-DGPHYSICS_ENABLE_JOLT=OFF` 或 `-DGPHYSICS_ENABLE_PHYSX=OFF` 即可验收单后端。每个后端运行同一套八项测试，另有 [BackendSelection](Tests/GPhysicsBackendChecks.cpp) 覆盖默认值、不可用与非法枚举、并行烹制、产物互拒、缓存归属及释放。双后端共 17 项，单后端共 9 项。

- [WorldPrecision](Tests/GPhysicsWorldPrecisionChecks.cpp) 覆盖原点和正负 10、100 公里处的接触、落体、休眠、唤醒和薄墙 CCD，还检查同一世界两组刚体跨原点移动、触发持续事件、远程射线和移除退出。运动学用例检查到达与停稳两步的速度和位姿、非整步目标、连续反向、显式速度、传送和刚体替换。
- [Sweep](Tests/GPhysicsSweepChecks.cpp) 覆盖实际刚体形状、斜坡切向、薄墙、网格接缝和同网格内的后续阻挡。
- [SurfaceContacts](Tests/GPhysicsSurfaceChecks.cpp) 检查浅折角支撑、贴面法线、零距离墙面、跨地块高差、离开支撑后的下落、滑动停止、斜面静摩擦和五层刚体堆叠。通过几何关系构造 0.025 毫米和 0.125 毫米的边缘接触，分别验证初始重叠的筛除与保留。
- [SharedMeshCooking](Tests/GPhysicsMeshCacheChecks.cpp) 检查指纹碰撞、预算、复合叶身份、网格恢复和世界替换。
