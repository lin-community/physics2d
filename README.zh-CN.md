# physics2d

[English](README.md) | 简体中文

纯 Lin 实现的确定性 2D 物理库：固定步长推进、空间哈希宽相、凸形状窄相、射线/AABB 查询、逐体休眠与无 GC 顺序冲量求解器。

## 特性

- **确定性固定步长推进**：`World2d.Step(dtMs)` 完全由调用方注入毫秒（不读取系统时钟、无随机数、无全局可变状态），内部按 `fixedDtMs` 累积并最多执行 `maxSubSteps` 个固定子步。相同初态与调用序列得到逐位一致的状态。
- **O(N) 空间哈希宽相**：复用平坦开放寻址格表与桶列表，采用免除法的逆格尺寸量化与平坦 SoA AABB/格范围存储，支持增量 `PushBody`/`UpdateBody`/`SwapRemoveBody` 维护，并通过 O(1) 规范交集格去重消除 Pass 2 哈希查找与 stamp 写入。跨越多格的大物体（如静态地面/侧墙）自动进入 oversized 列表单独检测，避免格表爆炸；常规刚体不做 O(N²) 全对扫描。
- **线程安全空间查询（`Raycast`、`QueryAabb` 与 `QueryAabbInto`）**：`World2d.Raycast(origin, dir, maxDist) -> ?Raycast2dHit` 提供 Circle、AABB 与凸逆时针 Polygon（Cyrus-Beck）的精确 `@NoGC` 解析求交，并在预计算方向倒数的只读 2D DDA 网格遍历上加速（超大射线自动回退线性扫描）。`World2d.QueryAabb(region) -> List[I64]` 与零分配 `World2d.QueryAabbInto(region, out)` 通过 O(1) 规范格去重按升序确定性返回重叠实体 ID（无 `Map` 分配、不修改内部状态、并发只读零数据竞争）。
- **逐体休眠与唤醒**：`Body.sleeping` 在动态刚体连续 `sleepTimeThresholdMs` 保持低于 `sleepSpeedThreshold` 后跳过积分与静态/休眠配对（默认由 `PhysicsOptions.allowSleeping` 开启）。醒着刚体碰撞、`RemoveBody`、`SetBody` 会确定性唤醒相关休眠体；内部增量维护活跃动态体计数，全休眠时 `Step` 直接 O(1) 快速返回。
- **精确凸形状窄相（`@NoGC`）**：Circle–Circle、AABB–AABB、Circle–AABB（含圆心落在盒内的最近面处理）、Circle–凸多边形（最近边界点/内部包含）与凸多边形 SAT（Polygon/Polygon 与 AABB/Polygon）。接触法线有限、单位长、统一由 A 指向 B；零距离重合使用确定性回退法线 `(1, 0)`，绝不除零。
- **Sequential Impulse 求解器（`@NoGC`）**：累积法向冲量、库伦切向摩擦冲量截断、带速度阈值的恢复系数、线性阻尼，以及带穿透 slop 与按步长缩放的 Baumgarte 因子位置修正。求解器缓冲全部由调用方复用，零堆分配。
- **严格校验与结构化错误**：`PhysicsErrorKind { DuplicateBody, InvalidBody, InvalidConfig, LimitExceeded }`；校验有限的位置/速度、正的尺寸、动态质量、恢复系数/摩擦区间、休眠阈值、位于 `maxPolygonVerts` 内的严格凸逆时针多边形与 `maxBodies` 上限。
- **零 `unsafe`、零外部绑定**：纯 Lin 实现，仅依赖 `lin-community/vecmath` 提供向量与 AABB 数学。

## 安装

```toml
[dependencies]
"lin-community/vecmath" = ">=0.1.5"
"lin-community/physics2d" = "0.1.7"
```

需要 Lin `>=0.22.0`。

```bash
lin fetch .
```

## 快速开始

```lin
import vecmath
import physics2d

pub fun Main() -> I64 {
	let opts = physics2d.PhysicsOptions{
		gravity: vecmath.Vec2.New(0.0, -9.81)
		fixedDtMs: 16.6667
		maxSubSteps: 4
		solverIterations: 6
		cellSize: 2.0
		linearDamping: 0.0
	}
	let world = match physics2d.World2d.New(opts) {
		.Ok(w) => w
		.Err(e) => {
			Println(e.ToString())
			return 1
		}
	}
	// 上表面位于 y = 0 的静态地面。
	let floor = physics2d.Body{
		entity: 1
		pos: vecmath.Vec2.New(0.0, -1.0)
		vel: vecmath.Vec2.Zero()
		shape: .Aabb{ halfX: 20.0; halfY: 1.0 }
		mass: 0.0
		restitution: 0.1
		friction: 0.5
		isStatic: true
	}
	match world.AddBody(floor) {
		.Ok(_) => {}
		.Err(e) => {
			Println(e.ToString())
			return 1
		}
	}
	// 从地面上方落下的小球。
	let ball = physics2d.Body{
		entity: 2
		pos: vecmath.Vec2.New(0.0, 3.0)
		vel: vecmath.Vec2.Zero()
		shape: .Circle{ radius: 0.5 }
		mass: 1.0
		restitution: 0.5
		friction: 0.3
	}
	match world.AddBody(ball) {
		.Ok(_) => {}
		.Err(e) => {
			Println(e.ToString())
			return 1
		}
	}
	var frame = 0
	for frame < 120 {
		match world.Step(16.6667) {
			.Ok(_) => {}
			.Err(e) => {
				Println(e.ToString())
				return 1
			}
		}
		frame += 1
	}
	match world.Body(2) {
		.Some(b) => Println("ball y = " + b.pos.y.ToString() + " sleeping = " + b.sleeping.ToString())
		.None => {}
	}
	match world.Raycast(vecmath.Vec2.New(0.0, 5.0), vecmath.Vec2.New(0.0, -1.0), 10.0) {
		.Some(hit) => Println("ray hit entity=" + hit.entity.ToString() + " d=" + hit.distance.ToString())
		.None => {}
	}
	let ids = world.QueryAabb(vecmath.Aabb2.FromCenterHalfExtents(vecmath.Vec2.Zero(), vecmath.Vec2.New(2.0, 2.0)))
	Println("query count = " + ids.Len().ToString())
	0
}
```

## API 概览

- 类型：`PhysicsLimits`、`PhysicsOptions`（含 `allowSleeping`、`sleepSpeedThreshold`、`sleepTimeThresholdMs`）、`Shape`（`Circle`/`Aabb`/`Polygon`）、`Body`（含 `sleeping`）、`Contact`、`Collision`、`BroadphasePair`、`Raycast2dHit`、`PhysicsErrorKind`、`PhysicsError`。
- 世界：`World2d.New(opts)`、`AddBody(body)`、`RemoveBody(entity) -> Bool`、`Body(entity) -> ?Body`、`SetBody(body)`、`Step(dtMs)`、`Raycast(origin, dir, maxDist) -> ?Raycast2dHit`、`QueryAabb(region) -> List[I64]`、`QueryAabbInto(region, out)`、`BodyCount()`、`ContactCount()`、`Contacts()`、`AccumulatorMs()`、`Clear()`。
- 宽相：`SpatialHash.New(cellSize)`、`FindPairs(bodies)`、`FindPairsPacked(poses, shapes)`、`PushBody(aabb)`、`UpdateBody(idx, aabb)`、`SwapRemoveBody(idx)`、`QueryAabbPacked(region)`、`Pairs()`、`PairCount()`、`OversizedCount()`、`TouchedCellCount()`、`Clear()`。
- 窄相：`Collide(pa, sa, pb, sb) -> Collision`、`ShapeAabb(pos, shape) -> Aabb2`。
- 求解器：`SolveContacts(poses, vels, invMasses, restitutions, frictions, contactA, contactB, contactNx, contactNy, contactPen, normalImpulses, tangentImpulses, velocityBias, contactMu, iterations, dt)`。

材质混合是确定性的：接触恢复系数取 `max(eA, eB)`，摩擦取 `sqrt(muA * muB)`。仅当穿透严格大于零时产生接触，恰好相切（重叠为零）不算接触。`Step(dtMs)` 校验 `dtMs` 有限且 `>= 0`，按 `fixedDtMs` 执行固定子步，超过 `maxSubSteps` 的积压会被确定性丢弃。

## 性能基线

在 Apple Silicon (`aarch64-macos`) 上使用官方 `Lin 0.22.0`（`--opt speed`, `samples=3, time=100ms`）实测，对比 `0.1.6` 基线（`pre_opt`）与 `0.1.7`（100% 安全零 `unsafe`）：

```bash
lin bench --opt speed --time 100ms --samples 3 .
```

| 基准 | 0.1.6 中位数 | 0.1.7 中位数 | 对比 `pre_opt` | B/op | allocs/op | 说明 |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| `BenchStep500Bodies` | 472.7 µs | 345.2 µs | -27.0% | 805 B | 0 | 静态容器内 500 个混合 Circle/AABB 刚体执行一次 `Step(16.6667)` |
| `BenchStep500BodiesSleeping` | 54.5 ns | 42.4 ns | -22.3% | 0 B | 0 | 500 个已进入稳态休眠刚体执行一次 `Step(16.6667)`（O(1) 活跃计数快退） |
| `BenchBroadphase1000Bodies` | 102.3 µs | 72.8 µs | -28.8% | 0 B | 0 | 1,000 个混合刚体、`cellSize = 4.0`、SoA 提升 Pass 2 与冷路径扩容 |
| `BenchOverlapPolygonSat` | 996.1 ns | 589.6 ns | -40.8% | 0 B | 0 | 六边形与八边形凸 SAT（扁平局部顶点投影 + 惰性 `Sqrt`） |
| `BenchSolver200Contacts` | 20.4 µs | 17.6 µs | -13.6% | 0 B | 0 | 200 个接触 × 6 次顺序冲量迭代（分相 LICM 友好循环 + 零变化精确收敛早退） |
| `BenchRaycastWorld1000` | 38.9 µs | 31.7 µs | -18.4% | 0 B | 0 | 1,000 个刚体世界中连续 64 条射线检测（只读 2D DDA + 预计算方向倒数） |
| `BenchQueryAabbWorld1000` | 70.4 µs | 69.0 µs | -2.0% | 13.6 KB | 138 | 1,000 个刚体世界中 64 次局部 AABB 查询（O(1) 规范格去重 + 原地实体 ID 映射） |
| `BenchQueryAabbIntoWorld1000` | 48.4 µs | 44.3 µs | -8.3% | 0 B | 0 | 64 次局部 AABB 查询复用调用方 `List[I64]` 缓冲（`World2d.QueryAabbInto`） |

八个基准均通过 `b.Keep(...)` 消费结果，未缓存固定答案或关闭校验。

## 测试

```bash
lin fmt --check .
lin check --deny-warnings --include-tests .
lin test --no-cache -v .
lin test --no-cache --opt speed -v .
lin test --no-cache --race -v .
```

覆盖内容：

- **第一层**：五类形状对及 AABB/Polygon SAT 与反向法线方向、自由落体位置/速度解析解（误差 `< 1e-9`）、线性阻尼闭式解、固定步长累积调度、恢复系数 `0.5`/`1.0` 反弹速度、库伦摩擦使滑块减速至停、静态刚体绝对不动、接触实体 ID/法线、刚体生命周期、Circle/AABB/Polygon 解析射线检测（含等距决胜与原点在内部回退）、`QueryAabb` 升序确定性排序与逐体休眠/唤醒状态机。
- **第二层（对抗）**：重复实体 ID，非法质量/尺寸/恢复系数/摩擦/位置/速度/休眠阈值，退化/顺时针/共线/重复顶点/NaN 多边形，`maxPolygonVerts` 与 `maxBodies` 边界（`limit` 通过、`limit + 1` 拒绝），零向量/NaN/Inf/负距离射线、超大 `maxDist` 与超大 `region` 回退、反向包围盒查询，以及同坐标重合圆零距离回退无 NaN/Inf。
- **第三层（对拍 + 压测 + 并发）**：200 个确定性随机混合刚体在 `cellSize = 1.0/4.0/100.0` 下与暴力 AABB 对参考逐对一致；300 条随机射线与 200 个随机 AABB 查询在 `cellSize = 1.0/4.0/100.0` 下与全量暴力扫描完全一致（含 oversized 静态地面/侧墙）；1,000 个刚体 600 步稳定性/确定性压测；1,000 个刚体休眠/唤醒确定性测试；4 协程并发独立世界步进与 4 协程共享只读世界并发 `Raycast`/`QueryAabb` 通过 `--race`。

## 已知限制

- 仅平移刚体：无旋转、角速度或转动惯量。
- 当前 `sleeping` 为逐体速度阈值模型（非完整联合连通岛 Island 休眠）；极端多体相互支撑堆叠可能需微调 `sleepSpeedThreshold` 或提高 `solverIterations`。
- 无关节约束（hinge/distance/slider），无连续碰撞检测（CCD）；高速或极薄物体可能穿透。
- 多边形必须是刚体局部坐标中的严格凸逆时针多边形；凹或顺时针多边形返回 `InvalidBody`。
- 每对形状只生成单点接触（无流形裁剪）；在默认 6 次求解迭代下，极高堆叠在重载时可能出现 Baumgarte slop/压缩。
- 宽相 `cellSize` 由调用方按场景调优：格子远大于刚体会增大桶内扇出，而跨越大量格子的巨大形状会自动进入 oversized 列表处理。

## 许可证

Apache-2.0
