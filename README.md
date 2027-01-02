# physics2d

English | [简体中文](README.zh-CN.md)

Pure-Lin deterministic 2D physics engine: fixed-step stepping, spatial hash broadphase, convex narrowphase, raycast/AABB queries, per-body sleeping, and a no-GC Sequential Impulse solver.

## Features

- **Deterministic fixed-step stepping**: `World2d.Step(dtMs)` accepts caller-injected milliseconds (no clock, RNG, or global state), accumulates time, and runs at most `maxSubSteps` fixed `fixedDtMs` substeps. Identical initial state and call sequence produce bit-identical state.
- **O(N) spatial hash broadphase**: a reusable flat open-addressed cell table with reusable bucket lists, division-free inverse-cell-size quantization, flat SoA AABB/range storage, incremental `PushBody`/`UpdateBody`/`SwapRemoveBody` maintenance, and O(1) canonical-cell pair deduplication (zero Pass-2 hash lookups and zero stamp writes). Oversized shapes (such as static floors or walls spanning many cells) are routed to a dedicated list instead of exploding the cell table. Never performs an O(N²) full pair scan for regular bodies.
- **Thread-safe spatial queries (`Raycast`, `QueryAabb` & `QueryAabbInto`)**: `World2d.Raycast(origin, dir, maxDist) -> ?Raycast2dHit` uses exact analytic `@NoGC` ray kernels for Circle, AABB, and convex CCW Polygon (Cyrus-Beck) over a read-only 2D DDA grid traversal with precomputed ray reciprocals and linear fallback for huge rays. `World2d.QueryAabb(region) -> List[I64]` and zero-allocation `World2d.QueryAabbInto(region, out)` return overlapping entity IDs in deterministic ascending order using O(1) canonical-cell deduplication (zero `Map` allocation, zero mutation of internal buffers, race-free under `--race`).
- **Per-body sleeping & wake propagation**: `Body.sleeping` skips integration and static/sleeping pair checks once a dynamic body stays below `sleepSpeedThreshold` for `sleepTimeThresholdMs` (enabled by default via `PhysicsOptions.allowSleeping`). Waking happens deterministically on collision with an awake body, `RemoveBody`, or `SetBody`. An incrementally maintained awake-dynamic counter lets `Step` return in O(1) when all dynamic bodies are asleep.
- **Exact convex narrowphase (`@NoGC`)**: Circle–Circle, AABB–AABB, Circle–AABB (including center-inside-box face resolution), Circle–Convex-Polygon (closest boundary point and containment), and Convex–Convex SAT (Polygon/Polygon, AABB/Polygon). Every contact normal is finite, unit length, and points from body A to body B; coincident centers use the deterministic fallback normal `(1, 0)` and never divide by zero.
- **Sequential Impulse solver (`@NoGC`)**: accumulated normal impulses, clamped Coulomb friction impulses, restitution with a velocity threshold, linear damping, and Baumgarte positional correction with penetration slop and a dt-scaled factor. All solver buffers are caller-owned and reused.
- **Strict validation and structured errors**: `PhysicsErrorKind { DuplicateBody, InvalidBody, InvalidConfig, LimitExceeded }`; validates finite positions/velocities, positive extents, dynamic mass, restitution/friction ranges, sleep thresholds, strictly convex CCW polygons within `maxPolygonVerts`, and `maxBodies` limits.
- **Zero `unsafe`, zero external bindings**: pure Lin plus `lin-community/vecmath` for vector/AABB math.

## Installation

```toml
[dependencies]
"lin-community/vecmath" = ">=0.1.5"
"lin-community/physics2d" = "0.1.7"
```

Requires Lin `>=0.22.0`.

```bash
lin fetch .
```

## Quick start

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
	// Static floor with rest top at y = 0.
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
	// Dynamic circle dropped above the floor.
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

## API overview

- Types: `PhysicsLimits`, `PhysicsOptions` (with `allowSleeping`, `sleepSpeedThreshold`, `sleepTimeThresholdMs`), `Shape` (`Circle`, `Aabb`, `Polygon`), `Body` (with `sleeping`), `Contact`, `Collision`, `BroadphasePair`, `Raycast2dHit`, `PhysicsErrorKind`, `PhysicsError`.
- World: `World2d.New(opts)`, `AddBody(body)`, `RemoveBody(entity) -> Bool`, `Body(entity) -> ?Body`, `SetBody(body)`, `Step(dtMs)`, `Raycast(origin, dir, maxDist) -> ?Raycast2dHit`, `QueryAabb(region) -> List[I64]`, `QueryAabbInto(region, out)`, `BodyCount()`, `ContactCount()`, `Contacts()`, `AccumulatorMs()`, `Clear()`.
- Broadphase: `SpatialHash.New(cellSize)`, `FindPairs(bodies)`, `FindPairsPacked(poses, shapes)`, `PushBody(aabb)`, `UpdateBody(idx, aabb)`, `SwapRemoveBody(idx)`, `QueryAabbPacked(region)`, `Pairs()`, `PairCount()`, `OversizedCount()`, `TouchedCellCount()`, `Clear()`.
- Narrowphase: `Collide(pa, sa, pb, sb) -> Collision`, `ShapeAabb(pos, shape) -> Aabb2`.
- Solver: `SolveContacts(poses, vels, invMasses, restitutions, frictions, contactA, contactB, contactNx, contactNy, contactPen, normalImpulses, tangentImpulses, velocityBias, contactMu, iterations, dt)`.

Material mixing is deterministic: contact restitution uses `max(eA, eB)` and friction uses `sqrt(muA * muB)`. A contact is emitted only for strictly positive penetration; touching edges at exactly zero overlap are not contacts. `Step(dtMs)` validates `dtMs` finite and `>= 0`, executes fixed substeps of `fixedDtMs`, and discards accumulated backlog beyond `maxSubSteps`.

## Performance Baselines

Measured on Apple Silicon (`aarch64-macos`) with official `Lin 0.22.0` (`--opt speed`, `samples=3, time=100ms`), comparing `0.1.6` baseline (`pre_opt`) vs `0.1.7` (100% safe / zero `unsafe`):

```bash
lin bench --opt speed --time 100ms --samples 3 .
```

| Benchmark | 0.1.6 Median | 0.1.7 Median | vs `pre_opt` | B/op | allocs/op | Notes |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| `BenchStep500Bodies` | 472.7 µs | 345.2 µs | -27.0% | 805 B | 0 | 500 mixed Circle/AABB bodies in a static arena, one `Step(16.6667)` |
| `BenchStep500BodiesSleeping` | 54.5 ns | 42.4 ns | -22.3% | 0 B | 0 | 500 settled sleeping bodies, O(1) awake-counter early-out |
| `BenchBroadphase1000Bodies` | 102.3 µs | 72.8 µs | -28.8% | 0 B | 0 | 1,000 mixed bodies, `cellSize = 4.0`, hoisted SoA Pass 2 + cold-path table growth |
| `BenchOverlapPolygonSat` | 996.1 ns | 589.6 ns | -40.8% | 0 B | 0 | 6-gon vs 8-gon convex SAT (flat local-vertex projection + lazy `Sqrt`) |
| `BenchSolver200Contacts` | 20.4 µs | 17.6 µs | -13.6% | 0 B | 0 | 200 contacts × 6 sequential impulse iterations (split LICM-friendly phases + exact zero-change convergence early-out) |
| `BenchRaycastWorld1000` | 38.9 µs | 31.7 µs | -18.4% | 0 B | 0 | 64 raycasts in a 1,000-body world (read-only 2D DDA + precomputed reciprocals) |
| `BenchQueryAabbWorld1000` | 70.4 µs | 69.0 µs | -2.0% | 13.6 KB | 138 | 64 local AABB queries in a 1,000-body world (O(1) canonical-cell dedup + in-place entity map) |
| `BenchQueryAabbIntoWorld1000` | 48.4 µs | 44.3 µs | -8.3% | 0 B | 0 | 64 local AABB queries reusing a caller-owned `List[I64]` buffer via `World2d.QueryAabbInto` |

All eight benchmarks consume results through `b.Keep(...)` without caching fixed answers or bypassing validation.

## Testing

```bash
lin fmt --check .
lin check --deny-warnings --include-tests .
lin test --no-cache -v .
lin test --no-cache --opt speed -v .
lin test --no-cache --race -v .
```

Coverage includes:

- **Layer 1**: all five shape-pair families plus AABB/Polygon SAT and reverse normal directions, analytic free-fall position/velocity (`error < 1e-9`), linear damping closed form, fixed-step accumulator scheduling, restitution `0.5`/`1.0` bounce velocity, Coulomb friction stopping a sliding box, static-body immovability, contact entity IDs/normals, body lifecycle, analytic Circle/AABB/Polygon raycasts (including tie-breaking and origin-inside fallback), ascending `QueryAabb` ordering, and per-body sleep/wake transitions.
- **Layer 2 (adversarial)**: duplicate entity IDs, invalid masses/extents/restitutions/frictions/positions/velocities/sleep thresholds, degenerate/clockwise/collinear/duplicate-vertex/NaN polygons, `maxPolygonVerts` and `maxBodies` boundaries (`limit` passes, `limit + 1` rejected), zero/NaN/Inf/negative ray inputs, huge `maxDist` and `region` fallbacks, inverted AABB queries, and coincident-circle zero-distance fallback without NaN/Inf.
- **Layer 3 (differential + stress + race)**: 200 deterministic random mixed bodies compared against brute-force AABB pairs across cell sizes `1.0`, `4.0`, `100.0`; 300 differential raycasts and 200 differential `QueryAabb` calls against brute-force full scans across cell sizes `1.0`, `4.0`, `100.0` (including oversized static walls/floor); 1,000-body 600-step stability/determinism stress test; 1,000-body sleep/wake determinism test; 4 concurrent coroutines stepping independent worlds and 4 concurrent coroutines issuing read-only `Raycast`/`QueryAabb` calls on a shared world under `--race`.

## Known Limitations

- Translation-only rigid bodies: no rotation, angular velocity, or rotational inertia.
- Per-body sleeping uses a speed-threshold model (not full connected-island sleeping); tall multi-body stacks may need tuned `sleepSpeedThreshold` or additional `solverIterations`.
- No joint constraints (hinge/distance/slider) and no continuous collision detection (CCD); very fast or extremely thin bodies can tunnel.
- Polygons must be strictly convex and counter-clockwise in body-local coordinates; concave or clockwise polygons are rejected as `InvalidBody`.
- Each shape pair generates a single contact point (no manifold clipping); tall stacks under heavy load can show Baumgarte slop/compression with the default 6 solver iterations.
- Broadphase cell size is a caller tuning parameter; a cell much larger than typical bodies increases bucket fan-out, while a very wide shape is handled through the oversized list.

## License

Apache-2.0
