import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import RrtConnectSandbox from "../../../../components/panels/global/rrt_connect/RrtConnectSandbox";
import rrtConnectPy from "../../../../../../python/navigation/global_planning/sampling/rrt_connect.py?raw";
import rrtConnectCpp from "../../../../../../cpp/src/global_planning/sampling/rrt_connect.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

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
                    default when any feasible path will do.
                </p>}
                ko={<p>
                    RRT는 시작점에서만 트리를 키운다. RRT-Connect(Kuffner &amp; LaValle, 2000)는
                    양끝에서 트리를 하나씩 키워 서로를 향해 뻗게 한다. 매 반복마다 한 트리가
                    탐사 스텝을 한 번 내딛는다. 그러면 다른 트리가 방금 생긴 노드를 향해,
                    도착하거나 장애물에 막힐 때까지 greedy하게 뻗는다. 두 트리가 중간에서
                    만나므로 어느 쪽도 전 구간을 가로지르지 않는다. 실제로 첫 경로를 빨리 찾는
                    편이라, 최적이 아니어도 경로 하나가 필요할 때 기본으로 많이 쓴다.
                </p>}
            />

            <h2>{t("EXTEND and CONNECT", "EXTEND와 CONNECT")}</h2>
            <T
                en={<>
                    <p>
                        The two trees play different roles. EXTEND is RRT's step: one{" "}
                        <InlineMath math="\eta"/> toward a uniform sample, which keeps the
                        Voronoi-bias exploration. CONNECT is greedy: it repeats EXTEND toward a{" "}
                        <em>fixed</em> target until Reached or Trapped. The greedy heuristic works here
                        because the target is an actual node of the other tree, already
                        known to be collision-free and connected to its root. No goal bias is
                        needed, since each tree already grows toward the other.
                    </p>
                    <p>
                        Two trees that each cover half the distance need roughly half the total size. To cover distance{" "}
                        <InlineMath math="L"/>, a tree has to spread that far, and if it grows
                        like a disc,
                    </p>
                    <BlockMath math="\text{work}(L) \;\sim\; c \cdot L^{2} \quad\Rightarrow\quad 2 \cdot \text{work}(L/2) \;=\; \tfrac{1}{2}\, \text{work}(L)"/>
                    <Terms items={[
                        ["L", "start-to-goal distance the search must span"],
                        ["\\text{work}(L)", <>tree size needed to reach distance <InlineMath math="L"/>. It grows superlinearly (area-like in 2D) because the tree fills space as it extends</>],
                        ["c", "a constant absorbing map clutter and step size"],
                    ]}/>
                    <p>
                        Each tree only spans half the distance, and because growth is
                        superlinear, two half-problems are cheaper than one whole one. The iteration counts
                        below the sandbox give the ratio for the current map.
                    </p>
                </>}
                ko={<>
                    <p>
                        두 트리의 역할은 서로 다르다. EXTEND는 RRT의 스텝과 같다. 균일 sample
                        쪽으로 <InlineMath math="\eta"/>만큼 한 번 뻗으며 Voronoi bias 탐사를
                        유지한다. CONNECT는 greedy하다. <em>고정된</em> 목표를 향해 Reached
                        또는 Trapped가 될 때까지 EXTEND를 반복한다. 목표가 상대 트리의 실제
                        노드라서 greedy해도 괜찮다. 충돌이 없고 상대 트리의 root까지 이어져
                        있음이 이미 확인된 상태이기 때문이다. 각 트리가 이미 상대를 향해
                        자라므로 goal bias도 필요 없다.
                    </p>
                    <p>
                        두 트리가 거리를 절반씩 맡으면 전체 트리 크기가 대략 절반이 된다. 거리{" "}
                        <InlineMath math="L"/>을 가로지르려면 트리가 그만큼 퍼져야 한다. 트리가
                        원판처럼 자란다고 하면
                    </p>
                    <BlockMath math="\text{work}(L) \;\sim\; c \cdot L^{2} \quad\Rightarrow\quad 2 \cdot \text{work}(L/2) \;=\; \tfrac{1}{2}\, \text{work}(L)"/>
                    <Terms items={[
                        ["L", "탐색이 가로질러야 하는 시작→goal 거리"],
                        ["\\text{work}(L)", <>거리 <InlineMath math="L"/>에 닿는 데 필요한 트리 크기. 트리가 뻗으면서 공간을 채우므로 superlinear(2D에서는 넓이에 비례)으로 자란다</>],
                        ["c", "맵의 복잡도와 스텝 크기를 흡수하는 상수"],
                    ]}/>
                    <p>
                        두 트리는 각자 절반 거리만 맡는다. 트리 크기가 superlinear로 자라므로
                        절반짜리 문제 둘이 전체 문제 하나보다 싸다. sandbox 아래에 표시되는 반복 수에서 현재 맵의 비율을 볼 수 있다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Probabilistically complete</strong>, like RRT, and usually
                        much faster to a first path (about 2× on the sandbox corridor).</li>
                    <li><strong>Not optimal</strong>: the connected path keeps the unnecessary turns of both
                    trees and may turn again where they connect. The RRT* family, covered next,
                        addresses this.</li>
                    <li><strong>No goal bias</strong>: bidirectional growth replaces it. That
                        is one parameter fewer to tune, and the bias can no longer keep pulling
                        the tree into a wall.</li>
                    <li><strong>The connecting segment must be checked</strong>: CONNECT stops within{" "}
                        <InlineMath math="\text{goal\_tol}"/> of the target, so the last segment between the
                        two trees needs its own collision check. Without it, a path could
                        pass through a thin wall.</li>
                </ul>}
                ko={<ul>
                    <li>RRT처럼 <strong>probabilistically complete</strong>고, 첫 경로는 보통 훨씬 빨리
                        찾는다 (sandbox 복도에서 약 2배).</li>
                    <li><strong>최적이 아니다</strong>: 연결된 경로에는 두 트리의 불필요한 꺾임이 남고, 연결 지점에서도 꺾일 수 있다. 다음에 나오는 RRT* 계열이
                        이 문제를 다룬다.</li>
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
            <Proof title={t("Why CONNECT terminates", "CONNECT가 반드시 끝나는 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> CONNECT repeats EXTEND toward a fixed
                            target <InlineMath math="q"/>. Each Advanced step moves the
                            tree's nearest node strictly closer:
                        </p>
                        <BlockMath math="\lVert q_{\text{new}} - q \rVert \;=\; \max\bigl(\lVert q_{\text{near}} - q \rVert - \eta,\; 0\bigr)"/>
                        <Terms items={[
                            ["q", <>the fixed connect target, a node of the other tree</>],
                            ["q_{\\text{near}},\\ q_{\\text{new}}", "the tree's nearest node and the steered new node"],
                            ["\\eta", "the step size. Steer clamps onto the target once it is within one step"],
                        ]}/>
                        <p>
                            Distance to <InlineMath math="q"/> decreases by{" "}
                            <InlineMath math="\eta"/> every Advanced step, so within{" "}
                            <InlineMath math="\lceil \lVert q_0 - q \rVert / \eta \rceil + 1"/>{" "}
                            steps CONNECT either Reaches or some step collides (Trapped).
                            Either way it returns. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> CONNECT는 고정 목표{" "}
                            <InlineMath math="q"/>를 향해 EXTEND를 반복한다. Advanced
                            스텝마다 트리의 nearest 노드가 엄밀히 가까워진다:
                        </p>
                        <BlockMath math="\lVert q_{\text{new}} - q \rVert \;=\; \max\bigl(\lVert q_{\text{near}} - q \rVert - \eta,\; 0\bigr)"/>
                        <Terms items={[
                            ["q", "고정된 connect 목표. 상대 트리의 노드다"],
                            ["q_{\\text{near}},\\ q_{\\text{new}}", "트리의 nearest 노드와 steer 된 새 노드"],
                            ["\\eta", "스텝 크기. 목표가 한 스텝 안에 들어오면 steer는 목표 위치를 그대로 반환한다"],
                        ]}/>
                        <p>
                            <InlineMath math="q"/>까지의 거리가 Advanced 스텝마다{" "}
                            <InlineMath math="\eta"/>씩 줄어드니,{" "}
                            <InlineMath math="\lceil \lVert q_0 - q \rVert / \eta \rceil + 1"/>{" "}
                            스텝 안에 Reached가 되거나 어느 스텝이 충돌한다(Trapped).
                            어느 쪽이든 반환한다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox is an S-corridor. A single tree must get through two turns,
                    while each RRT-Connect tree handles one turn and they connect
                    in the middle. The sandbox compares the iteration count with single-tree RRT on
                    the same seed (about 2× on average). The replay below is the repository
                    demo. On the open map the trees meet almost immediately.
                </p>}
                ko={<p>
                    sandbox는 S자 복도다. 단일 트리는 굽이 두 개를 모두 지나야 하지만,
                    RRT-Connect의 두 트리는 하나씩 맡아 가운데에서 연결된다. sandbox에서 같은 seed로 돌린 단일 트리 RRT와 반복 수를 비교한다 (평균 약 2배 차이). 아래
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
            </ol>
        </>
    )
}

export default RrtConnect
