import {T, useTr} from "../../../../libs/i18n";
import Proof from "../../../../components/Proof";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import RrtConnectSandbox from "../../../../components/panels/global/rrt_connect/RrtConnectSandbox";
import rrtConnectPy from "../../../../../../python/navigation/global_planning/sampling/rrt_connect.py?raw";
import rrtConnectCpp from "../../../../../../cpp/src/global_planning/sampling/rrt_connect.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const RrtConnect = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    RRT grows a tree from the start only. RRT-Connect (Kuffner &amp; LaValle,
                    2000) grows one from each end and drives them toward each other. In every
                    iteration one tree takes a single exploratory step. The other tree then
                    extends greedily toward the node just created, until it arrives or hits an
                    obstacle. The two trees meet partway, so neither has to cross the whole
                    problem. In practice it finds a first path quickly, which makes it a common
                    default when any feasible path will do. The input and output are the same as for RRT, with one extra
requirement: the goal must be a single configuration, because it becomes the root of a tree, and a path
found backwards from it must be usable forwards. The paper intends the method for problems without
differential constraints.
                </p>}
                ko={<p>
                    RRT는 시작점에서만 트리를 키운다. RRT-Connect(Kuffner &amp; LaValle, 2000)는
                    양끝에서 트리를 하나씩 키워 서로를 향해 뻗게 한다. 매 반복마다 한 트리가
                    탐사 스텝을 한 번 내딛는다. 그러면 다른 트리가 방금 생긴 노드를 향해,
                    도착하거나 장애물에 막힐 때까지 greedy하게 뻗는다. 두 트리가 중간에서
                    만나므로 어느 쪽도 전 구간을 가로지르지 않는다. 실제로 첫 경로를 빨리 찾는
                    편이라, 최적이 아니어도 경로 하나가 필요할 때 기본으로 많이 쓴다. 입력과 출력은 RRT와 같지만 조건이 하나 더 있다. goal이 트리의 뿌리가 되므로 goal은 configuration 하나여야 하고, goal에서 거꾸로 찾은 경로를
정방향으로도 쓸 수 있어야 한다. 논문도 differential constraint가 없는 문제를 대상으로 한다.
                </p>}
            />

            <h2>{t("EXTEND and CONNECT", "EXTEND와 CONNECT")}</h2>
            <T
                en={<>
                    <p>
                        EXTEND is one RRT step from the nearest node toward a target <InlineMath math="q"/>,
                        and it reports one of three outcomes:
                    </p>
                    <ul>
                        <li><strong>Reached</strong>: <InlineMath math="q"/> is within one step, the segment
                        is free, and <InlineMath math="q_{\text{new}} = q"/> is added.</li>
                        <li><strong>Advanced</strong>: a new
                        node <InlineMath math="q_{\text{new}} \neq q"/>, one
                        step <InlineMath math="\eta"/> closer, is added.</li>
                        <li><strong>Trapped</strong>: the segment is blocked and nothing is added.</li>
                    </ul>
                    <p>
                        The two trees use it in different ways. One tree takes a single EXTEND: one{" "}
                        <InlineMath math="\eta"/> toward a uniform sample, which keeps the
                        Voronoi-bias exploration. CONNECT is greedy: it repeats EXTEND toward a{" "}
                        <em>fixed</em> target while the outcome is Advanced. A failed greedy attempt costs
                        little, because it stops at the first blocked segment, and a successful one solves
                        the problem, because the target is a node of the other tree and already connected to
                        its root.
                    </p>
                    <p>
                        A rough estimate shows why two trees can be cheaper than one. Suppose a tree fills a
                        disc around its root as it grows. To cover distance <InlineMath math="L"/> its size
                        is then
                    </p>
                    <BlockMath math="\text{work}(L) \;\sim\; c \cdot L^{2} \quad\Rightarrow\quad 2 \cdot \text{work}(L/2) \;=\; \tfrac{1}{2}\, \text{work}(L)"/>
                    <Terms items={[
                        ["L", "start-to-goal distance the search must span"],
                        ["\\text{work}(L)", <>tree size needed to reach distance <InlineMath math="L"/>. It grows superlinearly (area-like in 2D) because the tree fills space as it extends</>],
                        ["c", "a constant absorbing map clutter and step size"],
                    ]}/>
                    <p>
                        Each tree spans half the distance, and because growth is superlinear, two half-problems are cheaper than one
whole one. With <InlineMath math="L^d"/> instead of <InlineMath math="L^2"/> the ratio
becomes <InlineMath math="2^{1-d}"/>, or 1/32 in six dimensions. This is a heuristic estimate, not a
theorem. The paper proves no rate of convergence, and with obstacles the trees do not grow like discs. The
iteration counts
                        below the sandbox give the ratio for the current map.
                    </p>
                </>}
                ko={<>
                    <p>
                        EXTEND는 가장 가까운 노드에서 목표 <InlineMath math="q"/> 쪽으로 가는 RRT 스텝 한 번이며, 결과는 셋 중 하나다.
                    </p>
                    <ul>
                        <li><strong>Reached</strong>: <InlineMath math="q"/>가 한 스텝 안에 있고 선분에 충돌이
                        없어 <InlineMath math="q_{\text{new}} = q"/>를 추가했다.</li>
                        <li><strong>Advanced</strong>: <InlineMath math="\eta"/>만큼 가까워진 새
                        노드 <InlineMath math="q_{\text{new}} \neq q"/>를 추가했다.</li>
                        <li><strong>Trapped</strong>: 선분이 막혀 아무것도 추가하지 않았다.</li>
                    </ul>
                    <p>
                        두 트리는 EXTEND를 서로 다르게 쓴다. 한 트리는 EXTEND를 한 번만 한다. 균일 sample
                        쪽으로 <InlineMath math="\eta"/>만큼 한 번 뻗으며 Voronoi bias 탐사를
                        유지한다. CONNECT는 greedy하다. <em>고정된</em> 목표를 향해 결과가 Advanced인 동안 EXTEND를 반복한다. 실패하면 처음 막힌 선분에서 멈추므로 낭비가 적다. 성공하면 문제가
풀린다. 목표가 상대 트리의 노드이고 이미 그 뿌리까지 이어져 있기 때문이다.
                    </p>
                    <p>
                        트리 두 개가 하나보다 쌀 수 있는 이유는 대략 다음과 같이 추정할 수 있다. 트리가 뿌리 주위의 원판을 채우며 자란다고 하자.
                        거리 <InlineMath math="L"/>을 덮는 데 필요한 크기는 다음과 같다.
                    </p>
                    <BlockMath math="\text{work}(L) \;\sim\; c \cdot L^{2} \quad\Rightarrow\quad 2 \cdot \text{work}(L/2) \;=\; \tfrac{1}{2}\, \text{work}(L)"/>
                    <Terms items={[
                        ["L", "탐색이 가로질러야 하는 시작→goal 거리"],
                        ["\\text{work}(L)", <>거리 <InlineMath math="L"/>에 닿는 데 필요한 트리 크기. 트리가 뻗으면서 공간을 채우므로 superlinear(2D에서는 넓이에 비례)으로 자란다</>],
                        ["c", "맵의 복잡도와 스텝 크기를 흡수하는 상수"],
                    ]}/>
                    <p>
                        두 트리는 각자 절반 거리만 맡는다. 트리 크기가 superlinear로 자라므로
                        절반짜리 문제 둘이 전체 문제 하나보다 싸다. <InlineMath math="L^2"/> 대신 <InlineMath math="L^d"/>을 쓰면
비율은 <InlineMath math="2^{1-d}"/>이고, 6차원에서는 1/32이다. 이것은 어림셈이지 정리가 아니다. 논문은 수렴 속도를 증명하지 않으며, 장애물이 있으면 트리가 원판처럼
자라지도 않는다. sandbox 아래에 표시되는 반복 수에서 현재 맵의 비율을 볼 수 있다.
                    </p>
                </>}
            />
            <h3>{t("One iteration by hand", "손으로 계산하는 반복 한 번")}</h3>
            <T
                en={<p>
                    Take an empty map, start <InlineMath math="(0,0)"/>,
                    goal <InlineMath math="(10,0)"/>, <InlineMath math="\eta = 1"/>, and the first
                    sample <InlineMath math="(3,4)"/>. EXTEND moves the start tree one unit in
                    direction <InlineMath math="(0.6, 0.8)"/> and
                    adds <InlineMath math="q_{\text{new}} = (0.6, 0.8)"/>. CONNECT then drives the goal tree
                    toward this node. The distance is <InlineMath math="\sqrt{9.4^2 + 0.8^2} = 9.434"/>, so
                    nine EXTEND calls return Advanced and the tenth, with 0.434 left, returns Reached. The
                    path has length <InlineMath math="1 + 9.434 = 10.434"/>, against the optimum 10, and a
                    single random sample was enough. Single-tree RRT with the
                    same <InlineMath math="\eta"/> needs at least ten successful extensions in roughly the
                    right direction, each with its own sample.
                </p>}
                ko={<p>
                    빈 맵에서 시작 <InlineMath math="(0,0)"/>,
                    goal <InlineMath math="(10,0)"/>, <InlineMath math="\eta = 1"/>이고 첫
                    sample이 <InlineMath math="(3,4)"/>라 하자. EXTEND는 시작
                    트리를 <InlineMath math="(0.6, 0.8)"/> 방향으로 1만큼
                    늘여 <InlineMath math="q_{\text{new}} = (0.6, 0.8)"/>을 추가한다. 이어서 CONNECT가 goal 트리를 이 노드
                    쪽으로 뻗는다. 거리는 <InlineMath math="\sqrt{9.4^2 + 0.8^2} = 9.434"/>이므로 EXTEND 아홉 번은 Advanced를
                    반환하고, 0.434가 남은 열 번째가 Reached를 반환한다. 경로 길이는 <InlineMath math="1 + 9.434 = 10.434"/>이고
                    최적은 10이다. 무작위 sample은 하나로 충분했다. <InlineMath math="\eta"/>가 같은 단일 트리 RRT는 대략 맞는 방향으로 적어도
                    열 번 확장에 성공해야 하고, 그때마다 sample이 하나씩 필요하다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Probabilistically complete</strong>, like RRT (proof below), and usually faster to a first path. On
the sandbox corridor it needs 525 iterations and 290 nodes on average, against 949 iterations and 576 nodes
for RRT (seeds 1 to 20).</li>
                    <li><strong>Not optimal</strong>: the connected path keeps the unnecessary turns of both
                    trees and may turn again where they connect. In the same runs the average cost is 54.1 against 51.9 for RRT,
so the faster search does not give a shorter path. The RRT* family, covered next,
                        addresses this.</li>
                    <li><strong>Cost</strong>: an iteration is more expensive than one of RRT, because
                    CONNECT may add many nodes. In the paper a long CONNECT needs a single nearest-neighbor
                    query. The proof of termination below explains why.</li>
                    <li><strong>No goal bias</strong>: bidirectional growth replaces it. That
                        is one parameter fewer to tune, and the bias can no longer keep pulling
                        the tree into a wall.</li>
                    <li><strong>The connecting segment must be checked</strong>: CONNECT stops within{" "}
                        <InlineMath math="\text{goal\_tol}"/> of the target, so the last segment between the
                        two trees needs its own collision check. Without it, a path could
                        pass through a thin wall.</li>
                </ul>}
                ko={<ul>
                    <li>RRT처럼 <strong>probabilistically complete</strong>하고(아래에서 증명), 첫 경로는 보통 더 빨리 찾는다. sandbox 복도에서 평균 반복 525번, 노드 290개가
들고, RRT는 949번, 576개가 든다(seed 1–20).</li>
                    <li><strong>최적이 아니다</strong>: 연결된 경로에는 두 트리의 불필요한 꺾임이 남고, 연결 지점에서도 꺾일 수 있다. 같은 실행에서 평균 비용은 54.1로 RRT의 51.9보다 크다. 탐색이 빠르다고 경로가 짧아지지는 않는다. 다음에 나오는 RRT* 계열이
                        이 문제를 다룬다.</li>
                    <li><strong>비용</strong>: CONNECT가 노드를 여럿 추가할 수 있으므로 반복 한 번은 RRT보다 비싸다. 논문에서는 긴 CONNECT에도
                    nearest-neighbor query가 한 번만 필요하다. 이유는 아래 종료 증명에서 설명한다.</li>
                    <li><strong>goal bias가 없다</strong>: 양방향 성장이 그 역할을
                        대신한다. 튜닝할 파라미터가 하나 줄고, bias가 트리를 벽 쪽으로 계속
                        당기는 문제도 없다.</li>
                    <li><strong>두 트리를 잇는 segment는 검사해야 한다</strong>: CONNECT는 목표의{" "}
                        <InlineMath math="\text{goal\_tol}"/> 안에서 멈추므로 마지막 연결
                        구간은 따로 collision checking을 해야 한다. 건너뛰면 얇은 벽을 관통하는 경로가
                        나올 수 있다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The two trees swap roles every iteration. One extends toward the sample
                    and the other connects to it:
                </p>}
                ko={<p>
                    두 트리는 매 반복 역할을 바꾼다. 한쪽이 sample을 향해 뻗고, 다른 쪽이 거기에
                    이으려 한다.
                </p>}
            />
            <Pseudocode code={`T_a ← {start};  T_b ← {goal}
repeat up to max_iterations:
    q_rand ← uniform sample                                   # 1
    q_new ← EXTEND(T_a, q_rand)                               # 2
    if q_new exists:
        q_meet ← CONNECT(T_b, q_new)                          # 3
        if q_meet exists and segment q_new → q_meet is free:  # 4
            return path(start → q_new) + path(q_meet → goal)
    swap(T_a, T_b)                                            # 5`}/>
            <T
                en={<ol>
                    <li>Uniform samples only. There is no goal bias, since each tree already
                        grows toward the other.</li>
                    <li>EXTEND is RRT's step: from the nearest node, one{" "}
                        <InlineMath math="\eta"/> toward the sample, collision-checked (Trapped
                        if blocked).</li>
                    <li>CONNECT repeats EXTEND toward the <em>fixed</em>{" "}
                        <InlineMath math="q_{\text{new}}"/> until within tolerance (Reached) or
                        blocked (Trapped). Steer clamps to the target, so the distance shrinks
                        at every step and the loop terminates.</li>
                    <li>The two meeting nodes can be up to a tolerance apart, so the segment between them is
                    collision-checked before the two paths are joined.</li>
                    <li>The swap keeps both trees growing. Without it one tree would do all
                        the exploring, and the argument above about halving the work would no
                        longer hold.</li>
                </ol>}
                ko={<ol>
                    <li>균일 sample만 쓴다. 각 트리가 이미 상대를 향해 자라므로 goal bias는
                        없다.</li>
                    <li>EXTEND는 RRT의 스텝과 같다. nearest 노드에서 sample 쪽으로{" "}
                        <InlineMath math="\eta"/>만큼 뻗고 충돌을 검사한다 (막히면
                        Trapped).</li>
                    <li>CONNECT는 <em>고정된</em> <InlineMath math="q_{\text{new}}"/>를
                        향해 허용 오차 안에 들거나(Reached) 막힐 때까지(Trapped) EXTEND를
                        반복한다. steer가 목표를 넘어가지 않으므로 거리가 매 스텝 줄고, 루프는
                        반드시 끝난다.</li>
                    <li>만난 두 노드는 허용 오차만큼 떨어져 있을 수 있다. 그래서 연결하기
                        전에 둘 사이의 segment를 collision checking한다.</li>
                    <li>swap 덕분에 두 트리가 모두 자란다. swap이 없으면 탐사를 한 트리가
                        도맡게 되어, 비용이 절반이 된다는 위의 논증이 성립하지 않는다.</li>
                </ol>}
            />
            <T
                en={<p>
                    <strong>Differences from the paper.</strong> The paper's CONNECT ends only when the
                    target is reached exactly, so the trees share a configuration and no extra check is
                    needed. The implementation here also stops within the goal tolerance, which is why step
                    4 checks the remaining segment. The paper also discusses variants. Replacing CONNECT by
                    EXTEND gives a more cautious bidirectional RRT. Replacing EXTEND by CONNECT makes both
                    trees greedy. Adding only the last node of a CONNECT keeps the trees small. The
                    repository implements the basic version only.
                </p>}
                ko={<p>
                    <strong>논문과의 차이.</strong> 논문의 CONNECT는 목표에 정확히 닿아야 끝난다. 두 트리가 configuration 하나를 공유하므로 추가
                    검사가 필요 없다. 이 구현은 goal 허용 오차 안에 들어와도 멈추기 때문에 4단계에서 남은 선분을 검사한다. 논문은 변형도 다룬다. CONNECT를
                    EXTEND로 바꾸면 더 조심스러운 양방향 RRT가 되고, EXTEND를 CONNECT로 바꾸면 두 트리가 모두 greedy해지며, CONNECT의 마지막
                    노드만 추가하면 트리가 작게 유지된다. 저장소는 기본 버전만 구현한다.
                </p>}
            />
            <Proof title={t("Why CONNECT terminates", "CONNECT가 반드시 끝나는 이유")}>
                <T
                    en={<p>
                        <strong>Claim.</strong> During one CONNECT toward a fixed <InlineMath math="q"/>,
                        the node just added is always the unique nearest node for the next EXTEND.
                        Let <InlineMath math="D"/> be the smallest distance from the tree
                        to <InlineMath math="q"/>, attained at <InlineMath math="q_{\text{near}}"/>. An
                        Advanced step gives
                    </p>}
                    ko={<p>
                        <strong>주장.</strong> 고정된 <InlineMath math="q"/>를 향한 CONNECT 한 번 동안, 방금 추가한 노드가 항상 다음
                        EXTEND의 유일한 nearest 노드다. 트리에서 <InlineMath math="q"/>까지의 최소
                        거리를 <InlineMath math="D"/>라 하고 <InlineMath math="q_{\text{near}}"/>에서 이 거리가 된다고 하자.
                        Advanced 스텝의 결과는 다음과 같다.
                    </p>}
                />
                <BlockMath math={t(
                    "\\lVert q_{\\text{new}} - q \\rVert = D - \\eta < D \\le \\lVert v - q \\rVert \\quad \\text{for every older node } v",
                    "\\lVert q_{\\text{new}} - q \\rVert = D - \\eta < D \\le \\lVert v - q \\rVert \\quad \\text{(먼저 있던 모든 노드 } v\\text{)}",
                )}/>
                <Terms items={[
                    ["q", t("the fixed target, a node of the other tree", "고정된 목표. 상대 트리의 노드다")],
                    ["q_{\\text{new}}", t("the node added by this step, on the segment from q_near to q", "이번 스텝에서 추가한 노드. q_near와 q를 잇는 선분 위에 있다")],
                    ["D", t("distance from the tree to q before the step", "스텝 이전에 트리에서 q까지의 거리")],
                    ["\\eta", t("step size", "step size")],
                ]}/>
                <T
                    en={<p>
                        The next EXTEND therefore starts from <InlineMath math="q_{\text{new}}"/>, and the
                        distance falls by <InlineMath math="\eta"/> in every Advanced step. CONNECT ends
                        after at most <InlineMath math="\lceil D/\eta \rceil"/> calls, with Reached, or
                        earlier with Trapped. <InlineMath math="\blacksquare"/> The claim also shows that
                        the nearest-neighbor query has to be made only once per CONNECT. The code here
                        repeats it in every step, which gives the same result at a higher cost.
                    </p>}
                    ko={<p>
                        따라서 다음 EXTEND는 <InlineMath math="q_{\text{new}}"/>에서 시작하고, 거리는 Advanced
                        스텝마다 <InlineMath math="\eta"/>씩 줄어든다. CONNECT는
                        많아야 <InlineMath math="\lceil D/\eta \rceil"/>번 호출한 뒤 Reached로 끝나거나 그 전에 Trapped로
                        끝난다. <InlineMath math="\blacksquare"/> 이 주장에 따르면 nearest-neighbor query는 CONNECT마다 한
                        번이면 된다. 이 저장소의 코드는 매 스텝 다시 찾는다. 결과는 같고 계산만 더 든다.
                    </p>}
                />
            </Proof>
            <Proof title={t("Probabilistic completeness", "Probabilistic completeness")}>
                <T
                    en={<>
                        <p>
                            <strong>Assumptions.</strong> A path of
                            length <InlineMath math="L"/> joins <InlineMath math="q_s"/> and <InlineMath math="q_g"/> with
                            clearance <InlineMath math="\delta > 0"/>, and samples are uniform and
                            independent. As on the RRT page,
                            let <InlineMath math="\nu = \min\{\delta, \eta\}"/> and place
                            balls <InlineMath math="B_0, \dots, B_m"/> of
                            radius <InlineMath math="\nu/5"/> along the path with
                            centers <InlineMath math="\nu/5"/> apart,
                            from <InlineMath math="q_s"/> to <InlineMath math="q_g"/>.
                        </p>
                        <ol>
                            <li>Consider only the iterations in which the start tree makes the EXTEND, that
                            is, every second one. The claim proved for RRT holds for any tree with a vertex
                            in <InlineMath math="B_i"/>, however its other vertices were added. A sample
                            in <InlineMath math="B_{i+1}"/> therefore becomes a vertex of the start
                            tree.</li>
                            <li>After <InlineMath math="m"/> such successes, some EXTEND
                            adds <InlineMath math="w \in B_m"/>, which is
                            within <InlineMath math="\nu/5"/> of <InlineMath math="q_g"/>. CONNECT from the
                            goal tree toward <InlineMath math="w"/> starts at a
                            node <InlineMath math="u"/> with</li>
                        </ol>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 길이 <InlineMath math="L"/>,
                            clearance <InlineMath math="\delta > 0"/>인
                            경로가 <InlineMath math="q_s"/>와 <InlineMath math="q_g"/>를 잇고, sample은 균일하고 독립이다.
                            RRT 페이지에서처럼 <InlineMath math="\nu = \min\{\delta, \eta\}"/>라 하고,
                            반지름 <InlineMath math="\nu/5"/>의 공 <InlineMath math="B_0, \dots, B_m"/>을 중심
                            간격 <InlineMath math="\nu/5"/>로 <InlineMath math="q_s"/>에서 <InlineMath math="q_g"/>까지
                            경로를 따라 놓는다.
                        </p>
                        <ol>
                            <li>시작 트리가 EXTEND를 맡는 반복, 곧 두 번에 한 번만 본다. RRT에 대해 증명한
                            주장은 <InlineMath math="B_i"/>에 vertex가 있는 트리라면 다른 vertex가 어떻게 추가되었든 성립한다.
                            따라서 <InlineMath math="B_{i+1}"/>에 떨어진 sample은 시작 트리의 vertex가 된다.</li>
                            <li>이런 성공이 <InlineMath math="m"/>번 쌓이면 어떤
                            EXTEND가 <InlineMath math="q_g"/>에서 <InlineMath math="\nu/5"/> 이내인 <InlineMath math="w \in B_m"/>을
                            추가한다. goal 트리에서 <InlineMath math="w"/>를 향한 CONNECT는 다음을 만족하는
                            노드 <InlineMath math="u"/>에서 시작한다.</li>
                        </ol>
                    </>}
                />
                <BlockMath math="\lVert u - w \rVert \le \lVert q_g - w \rVert \le \tfrac{\nu}{5} < \eta, \qquad \lVert u - q_g \rVert \le \tfrac{2\nu}{5} < \delta"/>
                <Terms items={[
                    ["w", t("the node just added to the start tree, near the goal", "시작 트리에 방금 추가된 goal 근처의 노드")],
                    ["u", t("node of the goal tree nearest to w. The root q_g is one candidate", "goal 트리에서 w에 가장 가까운 노드. 뿌리 q_g도 후보다")],
                    ["\\nu", t("min{δ, η}", "min{δ, η}")],
                    ["\\delta,\\ \\eta", t("clearance of the path and step size", "경로의 clearance와 step size")],
                ]}/>
                <T
                    en={<p>
                        Both points lie in the free ball of
                        radius <InlineMath math="\delta"/> around <InlineMath math="q_g"/>, so the first
                        EXTEND returns Reached and a path is found. The failure probability
                        after <InlineMath math="k"/> iterations is at most the RRT bound
                        for <InlineMath math="\lfloor k/2 \rfloor"/> iterations without goal bias, which
                        tends to zero exponentially. <InlineMath math="\blacksquare"/> The proof does not
                        use the greedy connection over long distances, so it says nothing about the speed
                        gained by it.
                    </p>}
                    ko={<p>
                        두 점 모두 <InlineMath math="q_g"/>를 중심으로 하는 반지름 <InlineMath math="\delta"/>의 free인 공 안에
                        있으므로 첫 EXTEND가 Reached를 반환하고 경로가 나온다. <InlineMath math="k"/>번 반복 뒤의 실패 확률은 goal
                        bias가 없는 RRT의 <InlineMath math="\lfloor k/2 \rfloor"/>번 반복에 대한 상한을 넘지 않고, 이 값은 지수적으로
                        0으로 간다. <InlineMath math="\blacksquare"/> 이 증명은 먼 거리의 greedy 연결을 쓰지 않으므로 그로 인해 얼마나
                        빨라지는지는 말해 주지 않는다.
                    </p>}
                />
            </Proof>

            <h2>{t("When Greedy Connection Does Not Help", "Greedy 연결이 도움이 되지 않는 경우")}</h2>
            <T
                en={<p>
                    CONNECT succeeds when long straight segments between the trees are free. In a map with
                    many short passages, almost every CONNECT is blocked after a few steps, and the
                    algorithm behaves like two RRTs that share the samples. If the goal lies in a pocket
                    with a narrow exit, the goal tree has to find that exit itself. This is often easier
                    than hitting the exit from outside, because the tree inside the pocket has nowhere else
                    to grow. A start in one narrow pocket and a goal in another remains hard for both trees.
                    The step size enters twice: a larger <InlineMath math="\eta"/> shortens CONNECT, but it
                    also makes the exploratory EXTEND fail more often in narrow places.
                </p>}
                ko={<p>
                    CONNECT는 두 트리 사이에 긴 직선 구간이 비어 있을 때 성공한다. 짧은 통로가 많은 맵에서는 거의 모든 CONNECT가 몇 스텝 만에 막히고,
                    알고리즘은 sample을 나눠 쓰는 RRT 두 개처럼 동작한다. goal이 출구가 좁은 막다른 공간 안에 있으면 goal 트리가 그 출구를 직접 찾아야 한다.
                    안쪽의 트리는 달리 자랄 곳이 없으므로 바깥에서 출구를 맞히는 것보다 쉬운 경우가 많다. 시작과 goal이 각각 좁은 공간 안에 있으면 두 트리 모두에게
                    어렵다. step size는 두 군데에 영향을 준다. <InlineMath math="\eta"/>를 키우면 CONNECT가 짧아지지만, 좁은 곳에서 탐사용
                    EXTEND가 더 자주 실패한다.
                </p>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox is an S-corridor. A single tree must get through two turns,
                    while each RRT-Connect tree handles one turn and they connect
                    in the middle. The sandbox compares the iteration count with single-tree RRT on
                    the same seed (949 against 525 on average over seeds 1 to 20). The replay below is the repository
                    demo. On the open map the trees meet almost immediately.
                </p>}
                ko={<p>
                    sandbox는 S자 복도다. 단일 트리는 굽이 두 개를 모두 지나야 하지만,
                    RRT-Connect의 두 트리는 하나씩 맡아 가운데에서 연결된다. sandbox에서 같은 seed로 돌린 단일 트리 RRT와 반복 수를 비교한다(seed 1–20 평균 949번과 525번). 아래
                    replay는 저장소 demo다. 열린 맵에서는 두 트리가 거의 즉시 만난다.
                </p>}
            />
            <RrtConnectSandbox/>
            <TraceReplay algo="rrt_connect" maps={["open01", "maze01"]} label={t(
                "Traces from the repository's RRT-Connect demo. Two trees grow from both endpoints and connect at the first collision-free meeting",
                "저장소 RRT-Connect demo의 trace. 두 트리가 양 끝점에서 자라다 충돌 없이 처음 만나는 곳에서 연결된다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    EXTEND and CONNECT are small private helpers over the shared tree. The
                    code checks which of the two trees is the start tree before joining the paths, so
                    the returned path always begins at the start. The full source follows.
                </p>}
                ko={<p>
                    EXTEND와 CONNECT는 공유 트리 위의 작은 private 헬퍼다. 연결할 때 어느 쪽이
                    시작 트리인지 확인하므로 반환 경로는 항상 시작점에서 출발한다. 전체 코드는
                    아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/rrt_connect.py",
                            code: rrtConnectPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/rrt_connect.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/rrt_connect.cpp",
                            code: rrtConnectCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/rrt_connect.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete RRT-Connect implementation, embedded from the repository sources",
                    "RRT-Connect 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    J. J. Kuffner, S. M. LaValle,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.2000.844730" target="_blank"
                       rel="noopener noreferrer">
                        <em>RRT-Connect: An Efficient Approach to Single-Query Path
                            Planning</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation, 2000.
                </li>
                <li>
                    S. M. LaValle, J. J. Kuffner,{" "}
                    <a href="https://doi.org/10.1177/02783640122067453" target="_blank"
                       rel="noopener noreferrer">
                        <em>Randomized Kinodynamic Planning</em>
                    </a>,
                    The International Journal of Robotics Research, 2001.
                </li>
                <li>
                    M. Kleinbort, K. Solovey, Z. Littlefield, K. E. Bekris, D. Halperin,{" "}
                    <a href="https://doi.org/10.1109/LRA.2018.2888947" target="_blank" rel="noopener noreferrer">
                        <em>Probabilistic Completeness of RRT for Geometric and Kinodynamic Planning with Forward Propagation</em>
                    </a>,
                    IEEE Robotics and Automation Letters 4(2), 2019.
                </li>
            </ol>
        </>
    )
}

export default RrtConnect
