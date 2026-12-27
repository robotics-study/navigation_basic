import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import FastRrtSandbox from "../../../../components/panels/global/fast_rrt/FastRrtSandbox";
import fastRrtPy from "../../../../../../python/navigation/global_planning/sampling/fast_rrt.py?raw";
import fastRrtCpp from "../../../../../../cpp/src/global_planning/sampling/fast_rrt.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const FastRrt = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    RRT* converges to the optimum but wastes part of its budget. It keeps
                    sampling regions the tree already covers, and it discards the iteration
                    whenever the straight extension is blocked. Fast-RRT (Wu et al., 2021)
                    targets these losses. The version here keeps the RRT* tree with
                    choose-parent and rewire, and adds three changes. It samples mainly where
                    the tree has not reached. It tries random directions when an extension is
                    blocked. Once a feasible path exists, it shortens the path with the
                    triangle inequality.
                </p>}
                ko={<p>
                    RRT*는 최적으로 수렴하지만 예산의 일부를 낭비한다. 트리가 이미 덮은 영역에서
                    계속 sample을 뽑고, 직선 확장이 막히면 그 반복을 버린다. Fast-RRT(Wu et al.,
                    2021)는 이 낭비를 줄인다. 여기 구현은 RRT* 트리와 choose-parent, rewire를
                    그대로 두고 세 가지를 더한다. 트리가 아직 닿지 않은 곳 위주로 sample을 뽑는다.
                    확장이 막히면 무작위 방향을 시도한다. 실행 가능한 경로가 생기면 삼각
                    부등식으로 그 경로를 줄인다.
                </p>}
            />

            <h2>{t("Three Additions to RRT*", "RRT*에 더한 세 가지 기법")}</h2>
            <T
                en={<>
                    <p>
                        The base is RRT*: sample, steer toward the sample from the nearest
                        node, choose the cheapest feasible parent in the neighborhood, and
                        rewire neighbors that get cheaper through the new node. Fast-RRT adds
                        three changes.
                    </p>
                    <p>
                        <strong>Fast-Sampling.</strong> A free draw is rejected while it
                        lands inside any existing node's reached radius, so samples
                        concentrate on unreached space:
                    </p>
                    <BlockMath math="\text{accept } q \iff q = \text{goal (biased draw)} \;\;\text{or}\;\; \min_{v \in \text{tree}} \lVert q - v \rVert > r_{\text{reached}}"/>
                    <Terms items={[
                        ["q", "the candidate random sample being tested for acceptance"],
                        ["v", "a node already in the search tree"],
                        ["\\lVert q - v \\rVert", "Euclidean distance from the sample to that node"],
                        ["r_{\\text{reached}}", <><strong>the new term</strong>: the reached radius. A free sample within this distance of any node is deemed already explored and redrawn (up to a bounded number of retries)</>],
                        ["\\text{goal (biased draw)}", <>with probability <InlineMath math="p"/> the sample is the goal itself, and that draw is always accepted so the tree can still reach the goal</>],
                    ]}/>
                    <p>
                        <strong>Random Steering.</strong> When the straight step toward the
                        sample is blocked, the iteration is not discarded. Random directions
                        are tried, and the first collision-free one is taken:
                    </p>
                    <BlockMath math="q_{\text{new}} = q_{\text{near}} + \eta\,(\cos\theta,\ \sin\theta), \qquad \theta \sim \mathrm{Uniform}(0, 2\pi)"/>
                    <Terms items={[
                        ["q_{\\text{new}}", "the candidate new node produced by a random probe"],
                        ["q_{\\text{near}}", <>the tree node nearest to the sample, from which the extension is attempted</>],
                        ["\\eta", "the step size: the fixed extension distance of one steer"],
                        ["\\theta", <><strong>the new term</strong>: a random heading drawn uniformly in <InlineMath math="[0, 2\pi)"/>, retried up to a bounded count until the step is collision-free</>],
                    ]}/>
                    <p>
                        <strong>Fast-Optimal.</strong> Once a node reaches the goal region,
                        the extracted path is shortcut by the triangle inequality: from each
                        kept waypoint, jump to the farthest later waypoint still reachable by
                        a collision-free straight segment. The cheapest shortened path so far
                        is kept, and it can improve at any time as in RRT*.
                    </p>
                </>}
                ko={<>
                    <p>
                        기본은 RRT*다. sample을 뽑고, nearest 노드에서 sample 쪽으로 steer하고,
                        neighborhood에서 가장 싼 실행 가능한 부모를 고르고, 새 노드를 거쳐 싸지는
                        이웃을 rewire한다. Fast-RRT는 여기에 세 가지를 더한다.
                    </p>
                    <p>
                        <strong>Fast-Sampling.</strong> goal bias로 뽑힌 것이 아닌 sample은
                        기존 노드의 reached 반경 안에 떨어지면 거부하고 다시 뽑는다. 그래서
                        sample이 트리가 아직 닿지 않은 공간에 몰린다.
                    </p>
                    <BlockMath math="\text{accept } q \iff q = \text{goal (biased draw)} \;\;\text{or}\;\; \min_{v \in \text{tree}} \lVert q - v \rVert > r_{\text{reached}}"/>
                    <Terms items={[
                        ["q", "받아들일지 검사 중인 후보 무작위 sample"],
                        ["v", "이미 탐색 트리에 있는 노드"],
                        ["\\lVert q - v \\rVert", "sample에서 그 노드까지의 유클리드 거리"],
                        ["r_{\\text{reached}}", <><strong>새로 추가된 항</strong>: reached 반경. 어느 노드로부터든 이 거리 안에 든 sample은 이미 탐사한 곳으로 보고 다시 뽑는다 (재시도 횟수에는 상한이 있다)</>],
                        ["\\text{goal (biased draw)}", <>확률 <InlineMath math="p"/>로 goal 자체를 sample로 쓴다. 트리가 goal에 닿을 수 있도록 이 sample은 항상 받아들인다</>],
                    ]}/>
                    <p>
                        <strong>Random Steering.</strong> sample 쪽 직선 스텝이 막혀도 반복을
                        버리지 않는다. 무작위 방향을 차례로 시도해 충돌이 없는 첫 방향을
                        취한다.
                    </p>
                    <BlockMath math="q_{\text{new}} = q_{\text{near}} + \eta\,(\cos\theta,\ \sin\theta), \qquad \theta \sim \mathrm{Uniform}(0, 2\pi)"/>
                    <Terms items={[
                        ["q_{\\text{new}}", "무작위 방향으로 만든 새 노드 후보"],
                        ["q_{\\text{near}}", <>sample에 가장 가까운 트리 노드. 확장을 시도하는 출발점이다</>],
                        ["\\eta", "step size. steer 한 번의 고정 확장 거리"],
                        ["\\theta", <><strong>새로 추가된 항</strong>: <InlineMath math="[0, 2\pi)"/>에서 균일하게 뽑는 무작위 방향. 충돌 없는 스텝이 나올 때까지 정해진 횟수만큼 다시 뽑는다</>],
                    ]}/>
                    <p>
                        <strong>Fast-Optimal.</strong> 노드가 goal 영역에 닿으면 추출한 경로를
                        삼각 부등식으로 줄인다. 남기기로 한 waypoint마다, 충돌 없는 직선으로
                        갈 수 있는 가장 먼 뒤쪽 waypoint로 건너뛴다. 이렇게 줄인 경로 중 가장
                        싼 것을 유지하고, RRT*처럼 anytime으로 개선한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>No new optimality proof</strong>: the three additions change{" "}
                        <em>where</em> and <em>how fast</em> the tree explores. The asymptotic
                        guarantee still comes from the RRT* rewiring. Fast-Sampling and Random
                        Steering are heuristics that reduce search-time variance, especially
                        through narrow passages.</li>
                    <li><strong>Difference from the paper</strong>: Wu et al. restart a plain
                        RRT in each outer iteration, and their Fast-Optimal <em>fuses
                        multiple paths</em> at crossing points. This repository keeps one
                        persistent RRT* tree and shortens a single path with the triangle
                        inequality instead, which is simpler.</li>
                    <li><strong>Anytime</strong>: the cheapest shortened path seen so far is
                        kept, so the result only improves. The loop always runs its full
                        budget.</li>
                    <li><strong>Probabilistically complete</strong>, like RRT. Rejection is
                        capped at a fixed number of retries, so every region keeps a positive
                        probability of being sampled.</li>
                    <li><strong>Shortcuts never lengthen the path</strong>: replacing a
                        subpath by a straight segment cannot make it longer (proof below).</li>
                    <li><strong>Cost</strong>: each iteration has RRT*'s nearest query,
                        near-set scan, and up to <InlineMath math="|N|"/> collision checks for
                        each of choose-parent and rewire. Added to that are the Fast-Sampling
                        rejection loop and, when blocked, the Random Steering attempts. Both
                        are bounded by the retry cap.</li>
                    <li><strong>Goal handling</strong>: the goal never enters the tree, so it
                        is never a nearest, near, or rewire candidate. Only the best path and
                        its cost are tracked.</li>
                </ul>}
                ko={<ul>
                    <li><strong>새로운 최적성 증명은 없다</strong>: 세 가지 변경은 트리가{" "}
                        <em>어디를</em>, <em>얼마나 빨리</em> 탐색하는지만 바꾼다. asymptotically optimal
                        보장은 여전히 RRT*의 rewire에서 나온다. Fast-Sampling과 Random
                        Steering은 탐색 시간의 분산을 줄이는 heuristic이고, 특히 좁은
                        통로에서 효과가 크다.</li>
                    <li><strong>논문과 다른 점</strong>: Wu et al.은 바깥 루프마다 plain RRT를
                        새로 시작하고, Fast-Optimal에서 <em>여러 경로를 교차점에서
                        합친다</em>. 이 저장소는 RRT* 트리 하나를 계속 유지하고, 대신 단일
                        경로를 삼각 부등식으로 줄인다. 더 단순한 방식이다.</li>
                    <li><strong>Anytime</strong>: 지금까지 본 가장 싼 경로를 유지하므로 결과는
                        좋아지기만 한다. 루프는 항상 예산을 다 쓴다.</li>
                    <li>RRT처럼 <strong>probabilistically complete</strong>다. 재시도 횟수에 상한이 있어서
                        어떤 영역이든 sample이 뽑힐 확률이 양수로 유지된다.</li>
                    <li><strong>shortcut은 경로를 늘리지 않는다</strong>: 부분 경로를 직선으로
                        바꾸면 길이가 늘지 않는다 (아래 증명).</li>
                    <li><strong>비용</strong>: 반복마다 RRT*의 nearest query와 near 집합 스캔이
                        든다. choose-parent와 rewire의 collision checking은 각각 최대{" "}
                        <InlineMath math="|N|"/>회다. 여기에 Fast-Sampling의 거부 루프가
                        더해지고, 확장이 막히면 Random Steering 시도도 더해진다. 둘 다 재시도
                        상한을 넘지 않는다.</li>
                    <li><strong>goal 처리</strong>: goal은 트리에 넣지 않으므로
                        nearest·near·rewire 후보가 되지 않는다. 최선 경로와 그 비용만
                        추적한다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The RRT* loop with sampling and extension replaced by the Fast-RRT
                    versions, and with a shortcut step after the goal test:
                </p>}
                ko={<p>
                    RRT* 루프에서 sampling과 확장을 Fast-RRT 방식으로 바꾸고, goal 검사 뒤에
                    shortcut 단계를 붙인다:
                </p>}
            />
            <Pseudocode code={`tree ← {start};  best ← ∞
repeat max_iterations times:
    q_rand ← goal w.p. p, else resample until outside every node's r_reached   # 1
    q_new  ← steer(nearest(q_rand), q_rand, η)                                 # 2
    if q_new blocked: q_new ← first collision-free random probe from q_near    # 3
    if still blocked: continue
    N ← tree nodes within near radius of q_new
    parent ← argmin over feasible v ∈ N of cost(v) + ‖v−q_new‖;  add q_new     # 4
    for u ∈ N: if routing through q_new is cheaper, re-parent u;  propagate    # 5
    if q_new reaches goal region:                                             # 6
        path ← shortcut(path_to(q_new) + goal)                                # 7
        if cost(path) < best: best ← cost(path);  publish path`}/>
            <T
                en={<ol>
                    <li>Fast-Sampling: the goal bias stays, but any other sample is redrawn
                        while it lies within <InlineMath math="r_{\text{reached}}"/> of a
                        node, up to a fixed number of retries. The tree spends less effort on
                        regions it already covers.</li>
                    <li>The ordinary steer toward the sample from the nearest node.</li>
                    <li>Random Steering runs only if the straight step is blocked. It tries
                        fixed-length steps in random directions until one is collision-free.
                        This helps the tree get through narrow gaps where straight extensions
                        keep colliding.</li>
                    <li>Choose-parent is the same as in RRT*. A farther neighbor may offer a
                        cheaper route than the nearest node.</li>
                    <li>Rewire is the same as in RRT*. A neighbor that gets cheaper through
                        the new node is re-parented, and the saving must propagate to its
                        whole subtree to keep the costs correct.</li>
                    <li>There is no early return. Reaching the goal only updates the best
                        path, and the loop keeps improving until the budget runs out.</li>
                    <li>Fast-Optimal: shorten the extracted path and keep it only if it beats
                        the best cost so far. The shortcut greedily jumps to the farthest
                        reachable waypoint in a single pass.</li>
                </ol>}
                ko={<ol>
                    <li>Fast-Sampling: goal bias는 그대로 둔다. 나머지 sample은 어느 노드로부터든{" "}
                        <InlineMath math="r_{\text{reached}}"/> 안에 있으면 정해진 횟수까지
                        다시 뽑는다. 이미 덮은 영역을 다시 탐색하는 일이 줄어든다.</li>
                    <li>nearest 노드에서 sample 쪽으로 뻗는 평범한 steer다.</li>
                    <li>Random Steering은 직선 스텝이 막혔을 때만 한다. 충돌 없는 스텝이 나올
                        때까지 무작위 방향으로 고정 길이 스텝을 시도한다. 직선 확장이 계속
                        부딪히는 좁은 gap을 지나는 데 도움이 된다.</li>
                    <li>choose-parent는 RRT*와 같다. nearest 노드보다 더 먼 이웃을 거치는
                        길이 더 쌀 수 있다.</li>
                    <li>rewire도 RRT*와 같다. 새 노드를 거쳐 싸지는 이웃은 부모를 바꾼다.
                        줄어든 비용은 부분 트리 전체에 전파해야 비용이 정확하게
                        유지된다.</li>
                    <li>조기 반환이 없다. goal에 닿으면 최선 경로만 갱신하고, 예산이 끝날
                        때까지 계속 개선한다.</li>
                    <li>Fast-Optimal: 추출한 경로를 줄인 뒤, 지금까지의 최선 비용보다 쌀 때만
                        채택한다. 갈 수 있는 가장 먼 waypoint로 greedy하게 건너뛰며 한 번만
                        훑는다.</li>
                </ol>}
            />
            <Proof title={t("Why the shortcut never makes a path worse", "shortcut이 경로를 더 나쁘게 만들지 않는 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> A shortcut replaces a run of waypoints{" "}
                            <InlineMath math="p_i, p_{i+1}, \dots, p_j"/> with the single
                            straight chord <InlineMath math="p_i \to p_j"/>, and it does so
                            only when that chord is collision-free. Its length compares to the
                            polyline it removes by the triangle inequality, applied along the
                            run:
                        </p>
                        <BlockMath math="\lVert p_i - p_j \rVert \;\le\; \sum_{k=i}^{j-1} \lVert p_k - p_{k+1} \rVert"/>
                        <Terms items={[
                            ["p_i,\\ p_j", "the kept endpoints of the shortcut: the waypoint jumped from and the farthest later waypoint still reachable by a straight collision-free segment"],
                            ["p_k, p_{k+1}", <>consecutive waypoints of the original polyline between <InlineMath math="p_i"/> and <InlineMath math="p_j"/></>],
                            ["\\lVert p_i - p_j \\rVert", "length of the replacement chord"],
                            ["\\sum_{k=i}^{j-1} \\lVert p_k - p_{k+1}\\rVert", "total length of the original subpath being replaced"],
                        ]}/>
                        <p>
                            Each greedy pass replaces disjoint runs. Summing the inequality over
                            them shows that the total length after is{" "}
                            <InlineMath math="\le"/> the total length before. So a shortcut never
                            makes the path longer, and the best path is replaced only by a
                            strictly cheaper one. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> shortcut은 연속한 waypoint{" "}
                            <InlineMath math="p_i, p_{i+1}, \dots, p_j"/>를 하나의 직선{" "}
                            <InlineMath math="p_i \to p_j"/>로 바꾼다. 이 직선에 충돌이 없을 때만
                            바꾼다. 구간을 따라 삼각 부등식을 적용하면 없어지는 polyline과
                            길이를 비교할 수 있다.
                        </p>
                        <BlockMath math="\lVert p_i - p_j \rVert \;\le\; \sum_{k=i}^{j-1} \lVert p_k - p_{k+1} \rVert"/>
                        <Terms items={[
                            ["p_i,\\ p_j", "shortcut의 양 끝점. 건너뛰기를 시작하는 waypoint와, 충돌 없는 직선으로 갈 수 있는 가장 먼 뒤쪽 waypoint"],
                            ["p_k, p_{k+1}", <><InlineMath math="p_i"/>와 <InlineMath math="p_j"/> 사이 원래 polyline의 연속한 waypoint</>],
                            ["\\lVert p_i - p_j \\rVert", "새로 놓는 직선의 길이"],
                            ["\\sum_{k=i}^{j-1} \\lVert p_k - p_{k+1}\\rVert", "대체되는 원래 부분 경로의 총 길이"],
                        ]}/>
                        <p>
                            greedy pass는 서로 겹치지 않는 구간들을 바꾼다. 구간마다 성립하는
                            부등식을 더하면, 바꾼 뒤의 총 길이는 바꾸기 전의 총 길이를 넘지
                            않는다. 따라서 shortcut은 경로를 더
                            길게 만들지 않는다. 최선 경로는 더 싼 경로가 나왔을 때만 바뀐다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox has a vertical wall with a single-cell gap. Start and goal sit
                    at the same height near the bottom, and the gap is near the top, so the path
                    has to go up, through the gap, and back down. Fast-Sampling spreads the tree
                    evenly and Random Steering helps it through the gap. The red Fast-RRT path is
                    smoother and gets through more often than the dashed RRT path with the same
                    seed. Press regrow to compare other seeds. The replay below is the
                    repository demo on the benchmark maps.
                </p>}
                ko={<p>
                    sandbox는 한 칸짜리 gap만 남긴 세로 벽이 있는 맵이다. start와 goal은 아래쪽
                    같은 높이에 있고 gap은 위쪽에 있다. 그래서 경로가 위로 올라가 gap을 지나 다시
                    내려와야 한다. Fast-Sampling은 트리를 고르게 펴고, Random Steering은 gap을
                    지나는 것을 돕는다. 빨간 Fast-RRT 경로는 같은 seed의 점선 RRT 경로보다
                    매끈하고, 통로를 지나는 데 더 자주 성공한다. 다시 키우기 버튼으로 seed를 바꿔
                    비교할 수 있다. 아래 replay는 벤치마크 맵에서 돌린 저장소 demo다.
                </p>}
            />
            <FastRrtSandbox/>
            <TraceReplay algo="fast_rrt" maps={["maze01", "open01"]} label={t(
                "Traces from the repository's Fast-RRT demo. Fast-Sampling keeps the tree spreading into unreached space, and every path shown has already been shortened",
                "저장소 Fast-RRT demo의 trace. Fast-Sampling이 트리를 미탐사 공간으로 계속 펴 나간다. 표시되는 경로는 이미 shortcut으로 줄인 것이다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The RRT* tree, choose-parent, and rewire come from the shared sampling
                    module. The Fast-RRT file adds Fast-Sampling, Random Steering, and the
                    greedy shortcut. The full source follows.
                </p>}
                ko={<p>
                    RRT* 트리와 choose-parent, rewire는 공유 sampling 모듈에 있다. Fast-RRT
                    파일은 여기에 Fast-Sampling, Random Steering, greedy shortcut을 더한다. 전체
                    코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/fast_rrt.py",
                            code: fastRrtPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/fast_rrt.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/fast_rrt.cpp",
                            code: fastRrtCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/fast_rrt.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete Fast-RRT implementation, embedded from the repository sources",
                    "Fast-RRT 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    Z. Wu, Z. Meng, W. Zhao, Z. Wu,{" "}
                    <a href="https://doi.org/10.3390/app112411777" target="_blank"
                       rel="noopener noreferrer">
                        <em>Fast-RRT: A RRT-Based Optimal Path Finding Method</em>
                    </a>,
                    Applied Sciences, 11(24):11777, 2021.
                </li>
                <li>
                    S. Karaman, E. Frazzoli,{" "}
                    <a href="https://doi.org/10.1177/0278364911406761" target="_blank"
                       rel="noopener noreferrer">
                        <em>Sampling-based Algorithms for Optimal Motion Planning</em>
                    </a>,
                    The International Journal of Robotics Research, 2011.
                </li>
                <li>
                    S. M. LaValle,{" "}
                    <a href="https://msl.cs.illinois.edu/~lavalle/papers/Lav98c.pdf"
                       target="_blank" rel="noopener noreferrer">
                        <em>Rapidly-Exploring Random Trees: A New Tool for Path Planning</em>
                    </a>,
                    Technical Report TR 98-11, Iowa State University, 1998.
                </li>
            </ol>
        </>
    )
}

export default FastRrt
