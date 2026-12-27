import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import SstSandbox from "../../../../components/panels/global/sst/SstSandbox";
import sstPy from "../../../../../../python/navigation/global_planning/sampling/sst.py?raw";
import sstCpp from "../../../../../../cpp/src/global_planning/sampling/sst.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Sst = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The RRT* variants on the earlier pages assume a <em>steering function</em> that
                    can draw an edge between any two given states. For many vehicles this is hard to
                    provide. A car cannot slide sideways to the sampled point, and connecting two
                    poses under its dynamics means solving a two-point boundary-value problem, which
                    often has no practical solution. SST (Stable Sparse RRT, Li, Littlefield &amp;
                    Bekris, 2016) does without a steering function. It picks a node, applies a{" "}
                    <em>random control</em> for a random duration, and adds the state where the
                    vehicle ends up. Growing the tree only by forward propagation produces many
                    redundant nodes, so SST maintains a set of witnesses and keeps only the cheapest node in
                    each neighborhood and prunes the rest.
                </p>}
                ko={<p>
                    앞에서 본 RRT* 계열은 모두 <em>steering function</em>을 전제한다. 두 상태가 주어지면 그
                    사이를 잇는 edge를 만들 수 있어야 한다. 실제 차량에서는 이것이 쉽지 않다. 자동차는
                    옆으로 미끄러져 sample 점에 갈 수 없고, dynamics를 지키며 두 자세를 이으려면 two-point
                    boundary value problem을 풀어야 하는데 현실적으로 풀기 어려운 경우가 많다. SST(Stable
                    Sparse RRT, Li, Littlefield &amp; Bekris, 2016)는 steering function을 쓰지 않는다.
                    노드 하나를 골라 <em>random control</em>을 random한 시간 동안 적용하고, 차량이 도착한
                    상태를 트리에 추가한다. 이렇게 forward propagation으로만 키우면 비슷한 노드가 많이
                    쌓인다. 그래서 SST는 neighborhood마다 비용이 가장 작은 노드만 남기고 나머지를 pruning한다. neighborhood는 witness
                    집합으로 정한다.
                </p>}
            />

            <h2>{t("Forward Propagation Without a Steering Function", "steering function 없는 forward propagation")}</h2>
            <T
                en={<>
                    <p>
                        This repository runs SST in a 2D world. The map answers whether a position, a
                        motion, and a disc-shaped footprint are collision-free, and the planner owns a
                        simple unicycle model. A state is <InlineMath math="(x, y, \theta)"/>, a control
                        is a forward speed and turn rate <InlineMath math="(v, \omega)"/> held constant,
                        and an edge is the arc obtained by Euler integration. Cost is the length of that
                        arc, so it can be compared with the earlier planners. The algorithm has two
                        radii:
                    </p>
                    <BlockMath math="x_{\text{sel}} = \arg\min_{x \in V_{\text{act}} \,\cap\, B(s, \delta_{\text{BN}})} \mathrm{cost}(x) \qquad\qquad \text{keep } x_{\text{new}} \iff \mathrm{cost}(x_{\text{new}}) < \mathrm{cost}\bigl(\mathrm{rep}(w)\bigr)"/>
                    <Terms items={[
                        ["x_{\\text{sel}}", "the node chosen to propagate from this iteration (BestNear)"],
                        ["V_{\\text{act}}", "the active node set, the nodes that can still be selected and grown"],
                        ["s", "the (goal-biased) sample drawn this iteration"],
                        ["B(s, \\delta_{\\text{BN}})", <>the ball of radius <InlineMath math="\delta_{\text{BN}}"/> around the sample</>],
                        ["\\mathrm{cost}(x)", <>accumulated arc length from the start to <InlineMath math="x"/></>],
                        ["\\delta_{\\text{BN}}", <><strong>the new term</strong>: the BestNear radius. Selection takes the cheapest active node near the sample instead of the nearest one, which favors growth along low-cost routes</>],
                        ["x_{\\text{new}}", "the state reached by propagating a random control forward from the selected node"],
                        ["w = \\mathrm{witness}(x_{\\text{new}})", <><strong>the new term</strong>: the witness responsible for <InlineMath math="x_{\text{new}}"/>. It is the nearest witness point, or a new one if none lies within <InlineMath math="\delta_s"/></>],
                        ["\\mathrm{rep}(w)", <>the current active representative of witness <InlineMath math="w"/> (none, if the witness is fresh)</>],
                    ]}/>
                    <p>
                        The BestNear radius <InlineMath math="\delta_{\text{BN}}"/> controls which node
                        grows. The cheapest active node near the sample is chosen, so the tree extends
                        along low-cost routes. The witness radius <InlineMath math="\delta_s"/> controls
                        which nodes are kept. Witness points are always more than{" "}
                        <InlineMath math="\delta_s"/> apart, each witness keeps a single active
                        representative, and a new node is added only when it is cheaper than its
                        witness&apos;s representative. The replaced node is deactivated. If it has no
                        children, it is pruned together with any inactive ancestors that are left without
                        children.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 저장소는 SST를 2D 공간에서 돌린다. 맵은 위치, 이동, 원판 모양 footprint에 충돌이
                        없는지만 답하고, planner가 간단한 unicycle 모델을 갖고 있다. 상태는{" "}
                        <InlineMath math="(x, y, \theta)"/>, control은 일정하게 유지하는 전진 속도와 회전
                        속도 <InlineMath math="(v, \omega)"/>, edge는 이를 Euler 적분해 얻은 호다. 비용은
                        arc의 길이라서 앞의 planner들과 비교할 수 있다. 알고리즘에는 반경이 두 개 있다.
                    </p>
                    <BlockMath math="x_{\text{sel}} = \arg\min_{x \in V_{\text{act}} \,\cap\, B(s, \delta_{\text{BN}})} \mathrm{cost}(x) \qquad\qquad \text{keep } x_{\text{new}} \iff \mathrm{cost}(x_{\text{new}}) < \mathrm{cost}\bigl(\mathrm{rep}(w)\bigr)"/>
                    <Terms items={[
                        ["x_{\\text{sel}}", "이번 반복에서 propagation을 시작할 노드 (BestNear)"],
                        ["V_{\\text{act}}", "active 노드 집합. 선택되어 자랄 수 있는 노드들"],
                        ["s", "이번 반복에 뽑은 sample (goal bias 적용)"],
                        ["B(s, \\delta_{\\text{BN}})", <>sample 둘레 반경 <InlineMath math="\delta_{\text{BN}}"/>의 공</>],
                        ["\\mathrm{cost}(x)", <>시작점에서 <InlineMath math="x"/>까지 누적된 호 길이</>],
                        ["\\delta_{\\text{BN}}", <><strong>새로 추가된 항</strong>: BestNear 반경. sample에서 가장 가까운 노드가 아니라 이 반경 안에서 비용이 가장 작은 active 노드를 골라, 비용이 낮은 경로를 따라 트리가 자라게 한다</>],
                        ["x_{\\text{new}}", "고른 노드에서 random control을 적용해 도착한 상태"],
                        ["w = \\mathrm{witness}(x_{\\text{new}})", <><strong>새로 추가된 항</strong>: <InlineMath math="x_{\text{new}}"/>을 담당하는 witness. 가장 가까운 witness 점이고, <InlineMath math="\delta_s"/> 안에 하나도 없으면 새로 만든다</>],
                        ["\\mathrm{rep}(w)", <>witness <InlineMath math="w"/>의 현재 active representative 노드 (새 witness면 없음)</>],
                    ]}/>
                    <p>
                        BestNear 반경 <InlineMath math="\delta_{\text{BN}}"/>은 어떤 노드에서 자랄지를
                        정한다. sample neighborhood의 active 노드 중 비용이 가장 작은 것을 고르므로 트리가 비용이 낮은
                        경로를 따라 뻗는다. witness 반경 <InlineMath math="\delta_s"/>는 어떤 노드를 남길지를
                        정한다. witness 점들은 서로 <InlineMath math="\delta_s"/>보다 멀리 떨어져 있고, 각
                        witness는 active representative 노드를 하나만 갖는다. 새 노드는 담당 witness의 representative보다 비용이
                        작을 때만 추가된다. 밀려난 노드는 inactive가 되고, 자식이 없으면 자식 없이 남은 inactive
                        조상들과 함께 pruning된다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>No steering or boundary-value solver</strong>: the tree grows only by
                        forward propagation of random controls, so SST can be used with dynamics for
                        which connecting two given states is hard.</li>
                    <li><strong>Sparse, bounded active set</strong>: witnesses are more than{" "}
                        <InlineMath math="\delta_s"/> apart and each keeps one representative, so for
                        a fixed <InlineMath math="\delta_s"/> the number of active nodes is bounded
                        regardless of the iteration count. In the sandbox it drops as{" "}
                        <InlineMath math="\delta_s"/> grows.</li>
                    <li><strong>Anytime, asymptotically near-optimal</strong>: the best cost never
                        increases. With fixed radii SST converges to a near-optimal cost. SST*, which
                        shrinks <InlineMath math="\delta_{\text{BN}}"/> and{" "}
                        <InlineMath math="\delta_s"/> over iterations, is asymptotically optimal.</li>
                    <li><strong>Probabilistically complete</strong> in the{" "}
                        <InlineMath math="\delta"/>-robust sense: the guarantee covers problems whose
                        solution has some clearance from obstacles, relative to the chosen radii.</li>
                    <li><strong>Cost</strong>: per iteration one BestNear scan over the active set
                        (<InlineMath math="O(|V_{\text{act}}|)"/>), one nearest-witness scan
                        (<InlineMath math="O(|W|)"/>), and the collision checks along the propagated
                        arc. There is no near-set search or rewiring.</li>
                </ul>}
                ko={<ul>
                    <li><strong>steering과 경계값 solver가 필요 없음</strong>: 트리가 random control의 forward
                        propagation으로만 자라므로, 두 상태를 잇기 어려운 dynamics에도 쓸 수 있다.</li>
                    <li><strong>sparse하고 bounded인 active 집합</strong>: witness들이 서로{" "}
                        <InlineMath math="\delta_s"/>보다 멀리 떨어져 있고 각자 representative를 하나만 갖는다.
                        그래서 <InlineMath math="\delta_s"/>가 고정이면 active 노드 수는 반복 횟수와
                        관계없이 bounded다. sandbox에서 <InlineMath math="\delta_s"/>를 키우면 이 수가
                        줄어든다.</li>
                    <li><strong>anytime, 점근적 near-optimal</strong>: 최선 비용은 늘지 않는다. 반경이
                        고정된 SST는 최적에 가까운 비용으로 수렴하고, 반복에 따라{" "}
                        <InlineMath math="\delta_{\text{BN}}"/>과 <InlineMath math="\delta_s"/>를 줄이는
                        SST*는 asymptotically optimal이다.</li>
                    <li><strong>probabilistically complete</strong>: <InlineMath math="\delta"/>-robust 의미에서 성립한다.
                        선택한 반경에 비해 장애물과 여유가 있는 해가 존재하는 문제에 대한 보장이다.</li>
                    <li><strong>비용</strong>: 반복마다 active 집합을 훑는 BestNear 한
                        번(<InlineMath math="O(|V_{\text{act}}|)"/>), 가장 가까운 witness를 찾는 스캔 한
                        번(<InlineMath math="O(|W|)"/>), propagation한 arc의 collision checking이 든다. near 집합
                        탐색과 rewire는 없다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Each iteration does one selection, one random propagation, and one test of whether the
                    new node is locally the best:
                </p>}
                ko={<p>
                    반복마다 노드를 하나 고르고, random control로 한 번 propagation하고, 새 노드를 남길지 한 번
                    검사한다.
                </p>}
            />
            <Pseudocode code={`V_active ← {start};  witnesses ← {start};  best ← ∞
repeat max_iterations times:
    s ← goal with probability p, else uniform sample
    x_sel ← cheapest active node within δ_BN of s (else nearest)   # 1
    x_new ← propagate random control (v, ω) forward;  skip if in collision  # 2
    w ← nearest witness to x_new;  add w if none within δ_s        # 3
    if w has a representative and cost(x_new) ≥ cost(rep(w)): skip # 4
    add x_new under x_sel;  rep(w) ← x_new
    if old representative existed: deactivate and prune its leaf chain # 5
    if x_new reaches goal region and beats best:                  # 6
        best ← that cost;  publish improved path`}/>
            <T
                en={<ol>
                    <li>BestNear selects by cost among the active nodes in the sample&apos;s ball. If
                        the ball is empty, it falls back to the nearest active node.</li>
                    <li>Forward propagation takes the place of steering. A random{" "}
                        <InlineMath math="(v, \omega)"/> is held for a random duration and
                        Euler-integrated. Every waypoint and the chord leading to it are
                        collision-checked, and any collision discards the whole arc.</li>
                    <li>Find the witness first. A new witness has no representative yet, so the first
                        node to reach it always passes the next test.</li>
                    <li>Test whether the node is locally the best: it is kept only if it is strictly cheaper than the
                        current representative of its witness. This keeps the active set sparse.</li>
                    <li>Pruning starts at the deactivated node and walks up, removing inactive nodes
                        that have no children, so a whole dead branch is removed at once.</li>
                    <li>Reaching the goal region updates the best solution but does not stop the
                        loop. The search uses the full iteration budget to improve it.</li>
                </ol>}
                ko={<ol>
                    <li>BestNear는 sample을 중심으로 한 공 안의 active 노드 중 비용이 가장 작은 것을 고른다.
                        공 안에 노드가 없으면 가장 가까운 active 노드를 쓴다.</li>
                    <li>steering 대신 forward propagation을 한다. random{" "}
                        <InlineMath math="(v, \omega)"/>를 random한 시간 동안 유지하며 Euler 적분하고,
                        waypoint와 그 사이 chord마다 collision checking을 한다. 하나라도 부딪히면 호 전체를
                        버린다.</li>
                    <li>담당 witness를 먼저 찾는다. 새로 만든 witness에는 representative가 없으므로, 처음 도착한
                        노드는 다음 검사를 항상 통과한다.</li>
                    <li>새 노드가 locally the best인지 검사한다. 새 노드는 담당 witness의 현재 representative보다 비용이 작을 때만 남는다. 이
                        규칙이 active 집합을 sparse하게 유지한다.</li>
                    <li>pruning은 inactive가 된 노드에서 시작해 위로 올라가며 자식이 없는 inactive 노드를
                        제거한다. 쓰이지 않는 가지가 한 번에 없어진다.</li>
                    <li>goal 영역에 닿으면 최선 해를 갱신하지만 루프를 멈추지는 않는다. 남은 반복을 모두
                        써서 해를 개선한다.</li>
                </ol>}
            />
            <Proof title={t("Why the active set stays bounded", "active 집합이 bounded로 남는 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> A witness is created only when a new
                            node lies farther than <InlineMath math="\delta_s"/> from every
                            existing witness. Hence the witness set{" "}
                            <InlineMath math="W"/> is <InlineMath math="\delta_s"/>-separated:
                        </p>
                        <BlockMath math="\forall\, w_i, w_j \in W,\ i \neq j:\quad \lVert w_i - w_j \rVert > \delta_s"/>
                        <Terms items={[
                            ["W", "the set of witness points accumulated so far"],
                            ["w_i, w_j", "any two distinct witnesses"],
                            ["\\delta_s", "the witness / sparsification radius"],
                        ]}/>
                        <p>
                                Place a ball of radius <InlineMath math="\delta_s/2"/> at each witness.
                                Separation makes these balls disjoint, and each of them lies inside the
                                reachable free region <InlineMath math="X"/> dilated by{" "}
                                <InlineMath math="\delta_s/2"/>. Comparing areas bounds the count:
                        </p>
                        <BlockMath math="|V_{\text{act}}| \;\le\; |W| \;\le\; \frac{\mu\!\left(X \oplus B(0, \delta_s/2)\right)}{\mu\!\left(B(0, \delta_s/2)\right)} \;=\; N_{\text{pack}}(\delta_s)"/>
                        <Terms items={[
                            ["|V_{\\text{act}}|", "the number of active nodes"],
                            ["|W|", <>the number of witnesses; each holds at most one active representative, so <InlineMath math="|V_{\text{act}}| \le |W|"/></>],
                            ["\\mu(\\cdot)", "area (Lebesgue measure) of a region"],
                            ["X \\oplus B(0, \\delta_s/2)", <>the reachable free region <InlineMath math="X"/> dilated by a <InlineMath math="\delta_s/2"/> ball (Minkowski sum)</>],
                            ["N_{\\text{pack}}(\\delta_s)", <><strong>the new term</strong>: an upper bound on the packing number. It is finite and depends on <InlineMath math="\delta_s"/> and the region, not on the iteration count</>],
                        ]}/>
                        <p>
                                The bound does not depend on how many iterations run, so active nodes
                                cannot accumulate without limit. A larger{" "}
                                <InlineMath math="\delta_s"/> lowers{" "}
                                <InlineMath math="N_{\text{pack}}"/>, and the active count in the sandbox
                                drops with it. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                                <strong>가정.</strong> witness는 새 노드가 기존의 모든 witness에서{" "}
                                <InlineMath math="\delta_s"/>보다 멀 때만 만들어진다. 따라서 witness 집합{" "}
                                <InlineMath math="W"/>의 점들은 서로 <InlineMath math="\delta_s"/>보다 멀리
                                떨어져 있다.
                        </p>
                        <BlockMath math="\forall\, w_i, w_j \in W,\ i \neq j:\quad \lVert w_i - w_j \rVert > \delta_s"/>
                        <Terms items={[
                            ["W", "지금까지 쌓인 witness 점 집합"],
                            ["w_i, w_j", "서로 다른 두 witness"],
                            ["\\delta_s", "witness / sparsification 반경"],
                        ]}/>
                        <p>
                                각 witness에 반경 <InlineMath math="\delta_s/2"/>인 공을 놓는다. witness들이
                                떨어져 있으므로 이 공들은 겹치지 않고, 모두 도달 가능한 자유 영역{" "}
                                <InlineMath math="X"/>를 <InlineMath math="\delta_s/2"/>만큼 팽창시킨 영역 안에
                                들어간다. 넓이를 비교하면 개수의 상한이 나온다.
                        </p>
                        <BlockMath math="|V_{\text{act}}| \;\le\; |W| \;\le\; \frac{\mu\!\left(X \oplus B(0, \delta_s/2)\right)}{\mu\!\left(B(0, \delta_s/2)\right)} \;=\; N_{\text{pack}}(\delta_s)"/>
                        <Terms items={[
                            ["|V_{\\text{act}}|", "active 노드 수"],
                            ["|W|", <>witness 수. 각 witness의 active representative가 많아야 하나이므로 <InlineMath math="|V_{\text{act}}| \le |W|"/></>],
                            ["\\mu(\\cdot)", "영역의 넓이 (Lebesgue 측도)"],
                            ["X \\oplus B(0, \\delta_s/2)", <>도달 가능한 자유 영역 <InlineMath math="X"/>를 <InlineMath math="\delta_s/2"/> 공으로 팽창시킨 것 (Minkowski 합)</>],
                            ["N_{\\text{pack}}(\\delta_s)", <><strong>새로 추가된 항</strong>: packing number의 상한. 유한하고, 반복 횟수가 아니라 <InlineMath math="\delta_s"/>와 영역으로 정해진다</>],
                        ]}/>
                        <p>
                                상한이 반복 횟수와 관계없으므로 active 노드가 끝없이 쌓이지 않는다.{" "}
                                <InlineMath math="\delta_s"/>가 클수록{" "}
                                <InlineMath math="N_{\text{pack}}"/>이 작아지고, sandbox의 active 노드 수도
                                줄어든다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox grows an SST tree around a large block. Raise the witness radius{" "}
                    <InlineMath math="\delta_s"/> from 0.3 to 0.5 and the number of active nodes
                    drops from about 730 to about 320 (seed 1). An RRT* with the same iteration
                    budget keeps all of its roughly 3,100 nodes. The replay below shows the repository
                    demo on the benchmark grids. Each arc is a forward-propagated unicycle control,
                    and branches disappear when a cheaper representative replaces them.
                </p>}
                ko={<p>
                    sandbox는 큰 블록을 돌아가는 SST 트리를 키운다. witness 반경{" "}
                    <InlineMath math="\delta_s"/>를 0.3에서 0.5로 올리면 active 노드가 약 730개에서 약
                    320개로 줄어든다(seed 1). 반복 횟수가 같은 RRT*는 약 3,100개의 노드를 모두 유지한다.
                    아래 replay는 벤치마크 grid에서 저장소 demo를 실행한 기록이다. 각 호는 unicycle
                    control을 forward propagation한 것이고, 비용이 더 작은 representative가 생기면 밀려난 가지가
                    사라진다.
                </p>}
            />
            <SstSandbox/>
            <TraceReplay vehicle algo="sst" maps={["maze01", "open01"]} label={t(
                "Traces from the repository's SST demo. Random controls are propagated forward into arcs, and witness pruning keeps the active tree sparse",
                "저장소 SST demo의 trace. random control을 forward propagation해 arc를 만들고, witness 규칙에 따른 pruning으로 active 트리를 sparse하게 유지한다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner implements the unicycle propagation and the witness bookkeeping (active
                    set, representative of each witness, leaf-chain pruning) with its own node arrays,
                    because the shared sampling tree has none of these. The full source in both
                    languages follows.
                </p>}
                ko={<p>
                    planner는 unicycle propagation과 witness 관리(active 집합, witness별 representative, leaf-chain
                    pruning)를 자체 노드 배열로 구현한다. 공용 sampling 트리에는 이런 기능이 없기
                    때문이다. 두 언어의 전체 코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/sst.py",
                            code: sstPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/sst.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/sst.cpp",
                            code: sstCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/sst.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete SST implementation, embedded from the repository sources",
                    "SST 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    Y. Li, Z. Littlefield, K. E. Bekris,{" "}
                    <a href="https://doi.org/10.1177/0278364915614386" target="_blank"
                       rel="noopener noreferrer">
                        <em>Asymptotically Optimal Sampling-based Kinodynamic Planning</em>
                    </a>,
                    The International Journal of Robotics Research, 2016.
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
                    S. Karaman, E. Frazzoli,{" "}
                    <a href="https://doi.org/10.1177/0278364911406761" target="_blank"
                       rel="noopener noreferrer">
                        <em>Sampling-based Algorithms for Optimal Motion Planning</em>
                    </a>,
                    The International Journal of Robotics Research, 2011.
                </li>
            </ol>
        </>
    )
}

export default Sst
