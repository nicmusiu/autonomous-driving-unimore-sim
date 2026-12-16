# Collision engine technical reference

The [C++17 library](../CMakeLists.txt) evaluates horizontal contact between oriented rectangles at one instant. Use the pair API for two moving bodies or the scenario API for one **ego** body against indexed static walls and prescribed moving bodies (**ghosts**). The caller supplies simultaneous poses and velocities, applies loads and advances time. There is no stored contact history.

Three operations have different outputs.

1. **Detection** finds positive geometric penetration, a direction and a representative application point.
2. **Contact dynamics** uses penetration and instantaneous relative motion to compute unilateral compression and sliding friction. An overlap can carry zero load.
3. **Wrench evaluation** assigns forces to bodies and computes moments about their respective centers of mass (CoMs). A scenario combines loads before computing roll and pitch.

## Getting started

Link `collision_engine::collision_engine` and include [collision_engine.hpp](../include/collision_engine.hpp). This complete program uses the default material and one prescribed obstacle.

```cpp
#include "collision_engine.hpp"
#include <iostream>

int main() {
    using namespace collision_engine;
    const StaticWalls walls{};
    const RectangleBody ego{{0, 0}, 4, 2, 0, {}, {2, 0}, 0};
    const RectangleBody other{{3.75, 0}, 4, 2, 0, {}, {}, 0};
    const auto pair = resolve_collision(ego, other);
    const auto load = evaluate_ego(ego, {other}, walls);
    if (pair.contact)
        std::cout << pair.contact->penetration << ' ' << load.fx << '\n';
}
```

Expected output is `0.25 -270000`. The normal points along world +X, the centroid is $(1.875,0)$ m and closing speed is 2 m/s. Compression contributes 250,000 N and damping adds 20,000 N. Ego receives the negative X force, with zero moments. Both calls describe the same interaction. Apply it only once.

[examples/integration.cpp](../examples/integration.cpp) also constructs a single open wall circuit, sets a nonzero box offset and height, prints all six components and advances two prescribed positions three times at 1 ms intervals. It does not integrate the printed loads.

## Public interface

All declarations below belong to `collision_engine`. The constructor is shown in class scope.

```cpp
std::optional<Contact> detect_contact(const RectangleBody& a, const RectangleBody& b);
PairResult resolve_collision(const RectangleBody& a, const RectangleBody& b,
                             const ContactProperties& properties = {});

class StaticWalls {
public:
    explicit StaticWalls(const std::vector<WallCircuit>& circuits = {}, double cell_size = 5.0);
    // Private implementation omitted.
};

Wrench evaluate_ego(const RectangleBody& ego, const std::vector<RectangleBody>& ghosts,
                    const StaticWalls& walls, const ContactProperties& properties = {});
```

| Operation | Input roles and result |
|---|---|
| `detect_contact` | Ordered bodies `a` and `b` define the normal convention. Returns geometry or `std::nullopt`. Even unused velocity fields must be valid. |
| `resolve_collision` | Same order, one set of properties for both sides. Returns geometry plus each body's load. Neither body is changed. |
| `StaticWalls` | Copies rectangle data and topology from `circuits` into an owned index. Empty by default. Rebuild when geometry, order, closure or cell size changes. |
| `evaluate_ego` | Uses `ego` as A for every pair, each wall or entry of `ghosts` as B, and one material for all. Pass `{}` for no ghosts and `StaticWalls{}` for no walls. Returns only ego's net wrench. Repeated entries count separately. |

Construct the index once, refresh all state records at each evaluation and keep the inputs unchanged during the call. Independent evaluations may share a read-only index. There are no IDs, self-contact exclusions or automatic updates of other bodies.

### Frames and input fields

World axes are right-handed with +Z up. Local +X is forward along length, +Y left along width. Positive yaw rotates +X toward +Y counterclockwise viewed from above. Use SI units throughout. All numerical inputs must be finite. Signed components may take either sign unless restricted below. Fields appear in aggregate initialization order.

| Field | C++ type | Meaning, frame and range |
|---|---|---|
| `Vec2::x`, `Vec2::y` | `double` each | Signed X and Y components in the enclosing field's frame and units. Default zero. |
| `RectangleBody::center_of_mass` | `Vec2` | World position $C$ of CoM from world origin, m. |
| `length` | `double` | Full extent $L$ along local X, m, strictly positive. |
| `width` | `double` | Full extent $W$ along local Y, m, strictly positive. |
| `yaw` | `double` | Heading $\psi$ from world +X, rad. No wrapping required. |
| `center_offset` | `Vec2` | Local displacement $o$ from CoM to geometric center, m. Positive forward and left. No containment check. |
| `velocity` | `Vec2` | World velocity $v$ at CoM, m/s. |
| `yaw_rate` | `double` | Angular velocity $\omega$ about world +Z, rad/s, positive counterclockwise. |
| `Wall::center` | `Vec2` | World position of geometric center, m. Also used as the stationary reference point. |
| `Wall::length` | `double` | Full local X extent, m, strictly positive. |
| `Wall::width` | `double` | Full local Y extent, m, strictly positive. |
| `Wall::yaw` | `double` | Local X heading in world, rad, same sign as body yaw. |
| `WallCircuit::segments` | `std::vector<Wall>` | Ordered boundary rectangles. Empty allowed. Consecutive indices encode adjacency. |
| `WallCircuit::closed` | `bool` | Default `true` joins last and first for grouping. Use `false` for an open chain. |

Value-initialized bodies and walls have zero dimensions and therefore require explicit dimensions before use.

### Results

| Field | C++ type | Meaning |
|---|---|---|
| `Contact::normal` | `Vec2` | Dimensionless unit vector in world XY along the selected axis toward B, with the tie convention below. Components between −1 and 1. |
| `Contact::penetration` | `double` | Strictly positive distance to separation along the selected axis, m. |
| `Contact::point` | `Vec2` | Overlap area centroid in world XY, m from world origin. No Z coordinate. |
| `PairResult::a`, `PairResult::b` | `Wrench` each | Loads acting on A and B respectively, each about its own CoM. |
| `PairResult::contact` | `std::optional<Contact>` | Engaged for detected overlap even if the normal force clamps to zero. |
| `Wrench::fx`, `fy` | `double` each | Signed resultant along world X and Y, N. |
| `Wrench::fz` | `double` | World Z force, N, always zero. |
| `Wrench::mx` | `double` | Right-hand moment about world X through CoM, N·m (roll component). |
| `Wrench::my` | `double` | Right-hand moment about world Y through CoM, N·m (pitch component). |
| `Wrench::mz` | `double` | Right-hand moment about world Z through CoM, N·m, positive counterclockwise (yaw). |

With no detected contact, pair loads are zero and the optional is empty. With no applied loads, `evaluate_ego` returns six zeros. A zero resultant cannot distinguish separation, unloading and cancellation. The scenario API exposes neither individual contacts nor a combined application point.

### Parameters and validation

The first five rows are `ContactProperties` members in declaration order. All rows use `double`. Material scalars have no coordinate frame.

| Name | Default | Units and domain | Response and numerical implications |
|---|---:|---|---|
| `stiffness` $k$ | 1,000,000 | N/m, ≥ 0 | Force slope versus penetration. Higher values resist overlap more strongly and increase sensitivity to pose error and step size. Zero leaves only damping. |
| `damping` $c$ | 10,000 | N·s/m, ≥ 0 | Scales normal speed. Raises closing loads, can unload separating contacts early. High values amplify velocity noise. |
| `friction_coefficient` $\mu$ | 0 | dimensionless, ≥ 0 | Sets limiting friction relative to compression. Zero disables friction. No upper bound imposed. |
| `friction_velocity_epsilon` $\epsilon$ | 0.1 | m/s, > 0 | Slip speed scale. Smaller values sharpen reversal and increase near-zero slope. Required even with friction disabled. |
| `contact_height_offset` $h$ | 0 | m, signed | World Z displacement from each relevant CoM, positive above. Scales roll and pitch linearly, without changing detection, slip or yaw. |
| `StaticWalls` argument `cell_size` $s$ | 5.0 | m, > 0 | World grid spacing in both directions. Smaller cells can reduce candidates but increase cell visits and storage. No material effect. |

[detail::validate](../src/pairwise.cpp) and the [index constructor](../src/scenario.cpp) throw `std::invalid_argument` for nonfinite values or domain violations. Wall validation uses equivalent body records. Grid conversion throws `std::out_of_range` for a floored cell coordinate outside $[-2^{63},2^{63})$ during construction or query. An empty index skips ego cell conversion. Finite inputs alone do not guarantee finite intermediate arithmetic or affordable grid coverage.

## Pair geometry and contact mechanics

The following operations follow [src/pairwise.cpp](../src/pairwise.cpp). [src/pairwise.hpp](../src/pairwise.hpp) shares validation, corner generation, planar resolution and height application with the scenario code. Its `detail` functions are internal and assume validation where appropriate.

### Geometry and state preparation

Define the quarter-turn $J(x,y)=(-y,x)$ and the scalar planar cross product $a\times_2 b=a_x b_y-a_y b_x$. For each body, `BoxFrame` constructs the world directions and rotated offset

$$
u=(\cos\psi,\sin\psi),\qquad l=Ju,\qquad
R=[u\;\;l],\qquad d=Ro,\qquad G=C+d.
$$

$R$ maps local components to world components. $G$ is the box center. With half-extents $a=L/2$ and $b=W/2$, the corners are $G\pm au\pm bl$. `local_corners` returns their displacements from $G$ in sign order $(++),(-+),(--),(+-)$. `detail::corners` produces world points for indexing.

If given $G$, recover $C=G-Ro$. For a rigidly attached point $Q$ with world XY velocity $v_Q$, supply

$$
v_C=v_Q+\omega J(C-Q).
$$

First rotate local velocity components into world axes using the orientation of their source frame. This conversion assumes planar rigid motion. Supplying the velocity of an offset point as CoM velocity introduces a spurious rotational contribution.

### Separating Axis Theorem

For rectangles, each possible separating face normal is parallel to one of the two axes of either box. `find_contact` evaluates $e$ in order $u_A,l_A,u_B,l_B$. For body $i$, projection onto $e$ has center $G_i\cdot e$ and radius

$$
\rho_i(e)=a_i|u_i\cdot e|+b_i|l_i\cdot e|.
$$

The code computes the relative center displacement before projection to avoid subtracting two separately assembled world centers.

$$
\Delta=(C_B-C_A)+(d_B-d_A),\quad
q_e=\Delta\cdot e,\quad
D_e=\rho_A(e)+\rho_B(e)-|q_e|.
$$

Any $D_e\le0$ ends detection immediately, including exact touching. Otherwise $\delta=\min_e D_e$ is the penetration. The radius sum gives the translation needed to reach touching even when one interval contains the other. In that case the intersection length alone would underestimate the required displacement.

Only a strict improvement replaces the current axis. For the first minimizing axis $e_*$, the normal $n$ equals $e_*$ if $q_{e_*}\ge0$ and $-e_*$ otherwise. **Direction ambiguity** occurs when the center separation projects to zero. The positive tested axis wins even for coincident centers. Swapping the arguments in such cases need not reverse the normal. No tie tolerance or previous normal is used.

### Overlap centroid

Positive SAT depth triggers polygon clipping. Coordinates $x$ here retain world axes with origin at $G_A$. Starting with A's four corner displacements, `clip` intersects the polygon with B's half-planes. For $(e,H)=(u_B,a_B)$ then $(l_B,b_B)$, apply

$$
x\cdot e\le H+\Delta\cdot e,\qquad
x\cdot(-e)\le H-\Delta\cdot e.
$$

For a plane $x\cdot m\le D$, define $s(x)=D-x\cdot m$. Walk edges $p\to q$ including the closing edge. When the inside test $s\ge0$ changes, emit

$$
p+\frac{s(p)}{s(p)-s(q)}(q-p).
$$

Then emit $q$ if inside. Two fixed buffers hold up to 64 vertices each, sufficient even allowing doubling on each of four passes. Fewer than three vertices after any pass rejects the contact.

For surviving vertices $x_0,\ldots,x_{N-1}$, `centroid` triangulates relative to $x_0$ to reduce cancellation for thin intersections. Put $z_i=x_i-x_0$ and $w_i=z_i\times_2 z_{i+1}$ for $1\le i\le N-2$. Each weight is twice a signed triangle area. The area-weighted world centroid is

$$
P=C_A+\left(d_A+x_{\rm local}\right),\qquad
x_{\rm local}=x_0+\frac{\sum_i w_i(z_i+z_{i+1})}{3\sum_i w_i}.
$$

An exactly zero weight sum also rejects contact. These checks can discard numerically degenerate overlaps after SAT. The centroid represents the entire intersection by one point, which may lie inside both bodies. It is not necessarily a surface point or the first point of impact.

### Velocity, compression and slip

`detail::resolve_pair` measures the lever from each CoM, including the effect of any offset through $P$. `contact_velocity` adds rigid rotation. With tangent $t=Jn$ the velocity conventions are

$$
r_i=P-C_i,\qquad v_{iP}=v_i+\omega_i Jr_i,\qquad
v_{\rm rel}=v_{BP}-v_{AP},\qquad
v_n=v_{\rm rel}\cdot n,\quad v_t=v_{\rm rel}\cdot t.
$$

Closing gives $v_n<0$. The spring penalizes overlap and damping resists closing. Clamping prevents tensile normal forces during separation.

$$
N=\max(0,k\delta-cv_n),\qquad
T=-\mu N\tanh(v_t/\epsilon),\qquad
F_B=Nn+Tt,\qquad F_A=-F_B.
$$

$T$ is the signed tangent component on B. The code skips friction when $N=0$ or $\mu=0$. Otherwise $T v_t\le0$ and $|T|\le\mu N$. For small slip at fixed $N$, $T\approx-(\mu N/\epsilon)v_t$. Large slip approaches the Coulomb limit. Zero slip produces zero friction, so there is no static sticking constraint. At exact touching even rapid closing produces no damping force because detection precedes resolution.

### Moments and reference changes

For each body extend $r_i$ with vertical component $h$ and $F_i$ with zero vertical force. Planar resolution computes yaw. `detail::apply_height` supplies the other components.

$$
M_{C_i}=(r_{ix},r_{iy},h)\times(F_{ix},F_{iy},0)
=(-hF_{iy},\ hF_{ix},\ r_{ix}F_{iy}-r_{iy}F_{ix}).
$$

Forces oppose exactly within a pair. Moments about different origins generally do not cancel. The pair API uses the same relative $h$ for both sides. Absolute CoM elevations are unknown, so a shared world contact elevation cannot be inferred. There is no roll or pitch velocity contribution to slip.

To express the returned wrench about another point $Q$, use three-dimensional positions in a common world frame. A positive displacement from $Q$ to $C$ contributes the following moment.

$$
F_Q=F_C,\qquad M_Q=M_C+(C-Q)\times F_C.
$$

For axes with local-to-world rotation $U$, return components to those axes with $U^\mathsf{T} F_Q$ and $U^\mathsf{T} M_Q$. For yaw alone use $U=\operatorname{diag}(R,1)$. Shifting a resultant requires the CoM displacement alone. Adding the contact lever again would double-count the existing moment.

## Scenario architecture and execution

[src/scenario.cpp](../src/scenario.cpp) implements index construction, broad-phase selection, circuit traversal and load reduction. All narrow-phase calculations reuse the pair solver.

```mermaid
flowchart TD
    A[Ordered wall rectangles] --> B[Validate and index once]
    B --> D
    C[Current ego and properties] --> D[Validate and query ego bounds]
    D --> E[Sort, deduplicate and filter wall indices]
    E --> F[Process candidates in circuit order]
    F --> G[Resolve each ego-wall pair]
    G --> H[Group loaded neighbors and merge closed seam]
    H --> I[Sum run averages across circuits]
    I --> J[Validate each ghost and add its pair load]
    J --> K[Apply height to net force and return ego wrench]
    subgraph Pair
        L[Box frames and SAT] -->|Positive depths| M[Clip and compute centroid]
        L -->|Separated or touching| Z[Zero load]
        M -->|Degenerate| Z
        M -->|Contact| N[Contact velocities and normal clamp]
        N --> O[Friction, opposite forces and CoM yaw moments]
    end
    G -. calls .-> L
    J -. calls .-> L
```

### Wall discretization and broad phase

The caller supplies **finished rectangles**. The library has no polyline conversion, corner extension, sampling interval or automatic connectivity inference. Choose center, length, thickness, yaw and order for each segment. Gaps remain gaps and overlapping segments can both carry load. Put independent obstacles in separate circuits. Closure changes grouping only and creates no extra geometry.

1. `StaticWalls` flattens segments in input order, recording each nonempty circuit's half-open index range and closure flag. Each wall becomes a body at its geometric center with zero offset, velocity and yaw rate.
2. `bounds` takes coordinate minima and maxima of four world corners to form an axis-aligned bounding box (AABB). `cell_at` maps $(x,y)$ to $(\lfloor x/s\rfloor,\lfloor y/s\rfloor)$, including correct flooring below zero. `visit_cells` includes both endpoint cells in each dimension. Every covered cell in a `std::map` keyed by pairs of signed 64-bit indices stores a vector of wall indices.
3. `nearby` visits the ego AABB cells, collects matching vectors, sorts indices and removes duplicates. Sorting restores boundary order regardless of cell traversal. It rejects strictly separated AABBs along either coordinate. Bounds touching survives to SAT.
4. Only surviving walls reach `resolve_pair`. The grid indexes no ghosts. Every supplied ghost is validated and tested against ego, even far away.

A wall spanning many cells is resolved at most once per query. Memory depends on total cell memberships. Query work includes cell lookups, sorting the collected indices including duplicates, traversing circuit ranges until candidates run out and testing survivors. Long diagonal walls can occupy large AABBs. Very fine grids can be expensive even with few rectangles, while coarse grids can admit most walls. There is no fixed bound on candidate count independent of scene size.

### Wall grouping and total load

For each interaction let $p_i=(F_{Ax},F_{Ay},M_{Az})$ with ego as A. `WallRun` records first and last indices, count and component sums. A wall is loaded if either planar force component differs from zero. Consecutive loaded **original indices** form one run. A skipped index, separation or unloaded overlap breaks adjacency. In a closed circuit with multiple runs, runs reaching both ends merge by adding sums and counts before division.

For wall runs $\mathcal R$ and ghosts $\mathcal G$, `evaluate_ego` computes

$$
(F_x,F_y,M_z)=\sum_{R\in\mathcal R}\frac{1}{|R|}\sum_{i\in R}p_i
+\sum_{j\in\mathcal G}p_j.
$$

For example, loaded indices 0 and 2 in a three-segment chain with unloaded index 1 contribute $p_0+p_2$ if open and $(p_0+p_2)/2$ if closed. Averaging reduces double counting at joints but gives each loaded segment equal weight regardless of length or overlap area. Yaw moments are averaged directly. Changes in run membership can change the total abruptly. Finally `apply_height` uses the net force, equivalent to applying a single common height to all terms by linearity.

## Validation

Run the [README build commands](../README.md) with `BUILD_TESTING` enabled. [CMakeLists.txt](../CMakeLists.txt) registers two tests. `collision_example_smoke` checks that the example runs successfully without asserting its output. `collision_reference` runs [tests/regression.cpp](../tests/regression.cpp) against [tests/reference_cases.txt](../tests/reference_cases.txt), the bundled dataset. There is no separate `test_data/` directory.

`check_pair` checks both detection paths for exact contact presence, compares normal, penetration and centroid when present, checks both six-component wrenches and verifies opposite XY forces. `check_scenario` compares all six ego components twice with the same index to detect retained state. `near` requires finite values and accepts actual $x$ and reference $y$ when

$$
|x-y|\le10^{-8}+10^{-11}\max(|x|,|y|).
$$

This is a regression tolerance, never a contact threshold. The 115 pairs and 19 scenes cover the following cases.

| Fixture names | Behavior exercised |
|---|---|
| `separated`, `touching`, `rotated_separation` | Rejection for gaps, exact boundary contact and rotated disjoint boxes. |
| `frontal`, `rear_end`, `equal_speed` | Opposing motion, closing from behind and compression without relative translation. |
| `lateral`, `oblique` | Side impact, tangential force and off-center yaw, including rotated offset geometry and yaw rates in the oblique case. |
| `contained_rotated`, `centered_tie` | Containment depth and centroid, deterministic first axis for identical centered squares. |
| `unloaded_overlap` | Positive penetration with clamped zero force. |
| `friction_regularization`, `rotation_only_slip` | Slip below the regularization scale and slip generated by angular motion alone. |
| `positive_contact_height`, `thin_far_from_origin` | Positive height moment signs and roughly one micrometre of overlap near million-metre coordinates. |
| `sweep_000` through `sweep_099` | Seed 749372 varies dimensions, poses, offsets, velocities and yaw rates. |
| `empty`, `no_ghost_to_wall_or_ghost_to_ghost` | Zero output with no obstacles or with mutually overlapping distant obstacles. Only ego output is observed. |
| `ghost_wall_and_independent_groups` | Multiple ghosts, adjacent walls, separate circuits and multi-cell candidates. |
| `closed_seam`, `open_seam` | Endpoint merging versus independent sums with the same geometry. |
| `unloaded_segment_breaks_group`, `adjacent_group` | Zero-force interruption versus averaging contiguous loads. |
| `moving_ghost_00` through `moving_ghost_11` | Twelve prescribed snapshots 0.05 s apart with changing ghost position and heading alongside walls. |

`check_validation` expects `std::invalid_argument` for a NaN yaw rate in detection and in a ghost, zero regularization speed and zero cell size. It does not exhaust all invalid domains or test grid overflow.

[tests/generate_reference.py](../tests/generate_reference.py) describes fixture provenance. The optional generator requires an external Python reference. Ordinary C++ tests use only the saved data. The generator represents an open seam in reference calculations by inserting a distant separator, while C++ consumes the explicit closure flag. It serializes one height and the fixtures use equal heights on both sides. Most fixtures use $(k,c,\mu,\epsilon,h)=(150000,20000,0.8,0.1,-0.12)$ in SI units, distinct from API defaults.

## Performance evidence

Historical measurements reported in the library README before this reference was added used an Intel Core i9-14900HX, GCC 13.3 Release and Python 3.12. Times are medians per evaluation, including state updates and checksum work.

| Workload | C++ | Python reference |
|---|---:|---:|
| Frictional overlapping pair | 111 ns | 7.72 µs |
| 1,000 indexed walls and 10 ghosts | 614 ns | 44.1 µs |

[benchmarks/benchmark.cpp](../benchmarks/benchmark.cpp) warms up with 1,000 calls, then takes the median of five trial means of 200,000 calls using `steady_clock`. The pair varies ghost X over a repeating 1,024-position sequence. The scene varies ego X along one open row of 2.1 m by 0.5 m walls spaced 2 m apart at Y = 1.15 m. The default grid is reused. C++ index construction from prepared segments was reported separately at about 0.10 ms.

**Benchmark discrepancy.** [benchmarks/benchmark_reference.py](../benchmarks/benchmark_reference.py) defaults to 20,000 calls per trial with the same warmup and trial count. It constructs scene ghosts from X = 3.4 m plus 8 m per index. C++ retains the final pair iteration's ghost X, $2.8+0.001(199999\bmod1024)=3.119$ m, before adding the same spacing. Python also includes rectangle generation in initialization timing. The scenes are comparable in scale but differ in initial state. These local measurements establish neither an exact speedup nor a worst-case execution time.

## Modeling and numerical limits

- Geometry is planar, rigid and rectangular. Vertical separation, banking, deformation, distributed pressure and multiple contact points per pair are absent. Roll and pitch are load components only.
- Detection samples the supplied pose. An object can cross a thin wall between calls. No swept test, time of impact, impulse, restitution target, force cap or penetration correction is provided.
- Severe penetration can place the centroid deep inside a body and switch the minimum axis abruptly. Large closing speeds or depths can generate large loads. The model contains no damage or crush law.
- The caller's mass, inertia, integration scheme and step size determine the resulting motion. High stiffness, damping or friction slope can make a coarse step oscillatory. Check convergence by reducing the step and comparing peak loads, overlap and motion. The example interval is no stability guarantee.
- Wall grouping depends on discretization and topology. Ghosts contribute independently. `evaluate_ego` computes no coupled response among other bodies. A caller handling two responsive bodies can use both outputs of `resolve_collision`.
- Strict comparisons near touching, axis ties and zero load can change branches under rounding. Use double precision and avoid fast math. CMake disables floating-point contraction for GNU and Clang or sets strict floating-point behavior on MSVC. Large world coordinates can still lose precision when recovering CoM levers.
- Fixture agreement establishes numerical regression coverage. It does not validate real impact forces, physical parameter choices or stability of an external integration method.
