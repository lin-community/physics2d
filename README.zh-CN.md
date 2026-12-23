# physics2d

纯 Lin 实现的确定性 2D 物理库：固定步长推进、空间哈希宽相、凸形状窄相与无 GC 顺序冲量求解器。

## 特性

- **确定性固定步长推进**：`World2d.Step(dtMs)` 完全由调用方注入毫秒（不读取系统时钟、无随机数、无全局可变状态），内部按 `fixedDtMs` 累积并最多执行 `maxSubSteps` 个固定子步。相同初态与调用序列得到逐位一致的状态。
- **O(N) 空间哈希宽相**：复用平坦开放寻址格表与桶列表，规范化 `(minId, maxId)` 对并去重。跨越多格的大物体（如静态地面/侧墙）自动进入 oversized 列表单独检测，避免格表爆炸；常规刚体不做 O(N²) 全对扫描。
- **精确凸形状窄相（`@NoGC`）**：Circle–Circle、AABB–AABB、Circle–AABB（含圆心落在盒内的最近面处理）、Circle–凸多边形（最近边界点/内部包含）与凸多边形 SAT（Polygon/Polygon 与 AABB/Polygon）。接触法线有限、单位长、统一由 A 指向 B；零距离重合使用确定性回退法线 `(1, 0)`，绝不除零。
- **Sequential Impulse 求解器（`@NoGC`）**：累积法向冲量、库伦切向摩擦冲量截断、带速度阈值的恢复系数、线性阻尼，以及带穿透 slop 与按步长缩放的 Baumgarte 因子位置修正。求解器缓冲全部由调用方复用，零堆分配。
- **严格校验与结构化错误**：`PhysicsErrorKind { DuplicateBody, InvalidBody, InvalidConfig, LimitExceeded }`；校验有限的位置/速度、正的尺寸、动态质量、恢复系数/摩擦区间、位于 `maxPolygonVerts` 内的严格凸逆时针多边形与 `maxBodies` 上限。
- **零 `unsafe`、零外部绑定**：纯 Lin 实现，仅依赖 `lin-community/vecmath` 提供向量与 AABB 数学。

## 安装

```toml
[dependencies]
"lin-community/vecmath" = ">=0.1.5"
"lin-community/physics2d" = "0.1.0"
```

需要 Lin `>=0.20.0`。

```bash
lin fetch .
```

## 快速开始

```lin
import vecmath
import physics2d

pub fun Main() -> I64 {
	let opts = PhysicsOptions{
		gravity: vecmath.Vec2.New(0.0, -9.81)
		fixedDtMs: 16.6667
		maxSubSteps: 4
		solverIterations: 6
		cellSize: 2.0
		linearDamping: 0.0
	}
	let world = match World2d.New(opts) {
		.Ok(w) => w
		.Err(e) => {
			Println(e.ToString())
			return 1
		}
	}
	// 上表面位于 y = 0 的静态地面。
	let floor = Body{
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
	let ball = Body{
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
		.Some(b) => Println("ball y = " + b.pos.y.ToString())
		.None => {}
	}
	0
}
```

## API 概览

- 类型：`PhysicsLimits`、`PhysicsOptions`、`Shape`（`Circle`/`Aabb`/`Polygon`）、`Body`、`Contact`、`PhysicsErrorKind`、`PhysicsError`。
- 世界：`World2d.New(opts)`、`AddBody(body)`、`RemoveBody(entity) -> Bool`、`Body(entity) -> ?Body`、`SetBody(body)`、`Step(dtMs)`、`BodyCount()`、`ContactCount()`、`Contacts()`、`AccumulatorMs()`、`Clear()`。
- 宽相：`SpatialHash.New(cellSize)`、`FindPairs(bodies)`、`FindPairsPacked(poses, shapes)`、`Pairs()`、`PairCount()`、`OversizedCount()`、`TouchedCellCount()`、`Clear()`。
- 窄相：`Collide(pa, sa, pb, sb) -> Collision`、`ShapeAabb(pos, shape) -> Aabb2`。
- 求解器：`SolveContacts(poses, vels, invMasses, restitutions, frictions, contactA, contactB, contactNx, contactNy, contactPen, normalImpulses, tangentImpulses, velocityBias, contactMu, iterations, dt)`。

材质混合是确定性的：接触恢复系数取 `max(eA, eB)`，摩擦取 `sqrt(muA * muB)`。仅当穿透严格大于零时产生接触，恰好相切（重叠为零）不算接触。`Step(dtMs)` 校验 `dtMs` 有限且 `>= 0`，按 `fixedDtMs` 执行固定子步，超过 `maxSubSteps` 的积压会被确定性丢弃。

## 性能基线

使用隔离官方 Lin `0.20.2` 在 `aarch64-macos` 实测（`LIN_HOME=lin/.lin/toolchains/0.20.2`）：

```bash
$LIN bench . --samples 5 --time 200ms
```

| 基准 | 中位数 | allocs/op | 说明 |
| :--- | ---: | ---: | :--- |
| `BenchStep500Bodies` | 2.6 ms | 1 | 静态容器内 500 个混合 Circle/AABB 刚体执行一次 `Step(16.6667)` |
| `BenchBroadphase1000Bodies` | 1.8 ms | 0 | 1,000 个混合刚体、`cellSize = 4.0`、复用空间哈希 |
| `BenchOverlapPolygonSat` | 15.8 µs | 0 | 六边形与八边形凸 SAT 重叠检测 |
| `BenchSolver200Contacts` | 274.6 µs | 0 | 200 个接触 × 6 次顺序冲量迭代与位置修正 |

四个基准均通过 `b.Keep(...)` 消费结果；`BenchStep500Bodies` 与 `BenchBroadphase1000Bodies` 在迭代间保持真实的 world/scene，而非缓存固定答案。

说明：`BenchStep500Bodies` 在本机略高于 `< 1.5 ms` 的软参考目标。实测瓶颈来自 Lin `0.20.2` 下约 1,000 个稳定接触的标量求解器列表访问与宽相格表维护；宽相仍为期望线性复杂度，求解器/窄相稳态零分配，且基准未关闭任何校验或正确性检查。

## 测试

```bash
$LIN fmt --check .
$LIN check --deny-warnings .
$LIN test --no-cache .
$LIN test --no-cache --race .
$LIN bench . --samples 5 --time 200ms
```

覆盖内容：

- **第一层**：五类形状对及 AABB/Polygon SAT 与反向法线方向、自由落体位置/速度解析解（误差 `< 1e-9`）、线性阻尼闭式解、固定步长累积调度、恢复系数 `0.5`/`1.0` 反弹速度、库伦摩擦使滑块减速至停、静态刚体绝对不动、接触实体 ID/法线与刚体生命周期。
- **第二层（对抗）**：重复实体 ID，非法质量/尺寸/恢复系数/摩擦/位置/速度，退化/顺时针/共线/重复顶点/NaN 多边形，`maxPolygonVerts` 与 `maxBodies` 边界（`limit` 通过、`limit + 1` 拒绝），非法选项与 `Step` 时间步，以及同坐标重合圆零距离回退无 NaN/Inf。
- **第三层（对拍 + 压测 + 并发）**：200 个确定性随机混合刚体在 `cellSize = 1.0/4.0/100.0` 下与 O(N²) 暴力 AABB 对参考实现逐对完全一致（含 oversized 去重与对顺序确定性）；1,000 个动态 Circle/AABB 刚体加静态地面/侧墙模拟 600 个固定步，断言 0 NaN/Inf、位置受容器约束、接触法线单位长，且两个独立世界在第 100/300/600 帧逐位一致；4 个协程各自推进独立世界通过 `--race`。

## 已知限制

- 仅平移刚体：无旋转、角速度或转动惯量。
- 无关节约束（hinge/distance/slider），无连续碰撞检测（CCD）；高速或极薄物体可能穿透。
- 多边形必须是刚体局部坐标中的严格凸逆时针多边形；凹或顺时针多边形返回 `InvalidBody`。
- 每对形状只生成单点接触（无流形裁剪）；在默认 6 次求解迭代下，极高堆叠在重载时可能出现 Baumgarte slop/压缩。
- 宽相 `cellSize` 由调用方按场景调优：格子远大于刚体会增大桶内扇出，而跨越大量格子的巨大形状会自动进入 oversized 列表处理。

## 许可证

Apache-2.0
