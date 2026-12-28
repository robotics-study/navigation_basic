import {T, useTr} from "../../../../libs/i18n";
import Proof from "../../../../components/Proof";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import RrtStarSandbox from "../../../../components/panels/global/rrt_star/RrtStarSandbox";
import rrtStarPy from "../../../../../../python/navigation/global_planning/sampling/rrt_star.py?raw";
import rrtStarCpp from "../../../../../../cpp/src/global_planning/sampling/rrt_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const RrtStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    RRT stops improving once it finds a path. Whatever jagged route the first
                    branch took is the final answer. RRT* (Karaman &amp; Frazzoli, 2011) keeps
                    the same growth loop and adds two local steps. Every new node first{" "}
                    <em>chooses</em> the cheapest parent in its neighborhood, then becomes the
                    new parent of any nearby node that gets cheaper through it. Repeating these
                    two steps makes the path cost converge to the optimum, provided the neighborhood is large enough. This page
shows why both steps are correct, works through them on numbers, and derives how large the neighborhood has
to be.
                </p>}
                ko={<p>
                    RRT는 경로를 한 번 찾으면 더 개선하지 않는다. 첫 가지가 지나간 삐죽삐죽한
                    길이 그대로 최종 답이 된다. RRT*(Karaman &amp; Frazzoli, 2011)는 같은 성장
                    루프에 국소적인 단계 둘을 더한다. 새 노드는 먼저 neighborhood에서 비용이 가장 낮은
                    부모를 <em>고른다</em>. 그다음 자신을 거치면 더 싸지는 주변 노드가 있으면
                    그 노드의 부모가 된다. neighborhood가 충분히 크면, 이 두 단계를 반복할 때 경로 비용이 최적으로
                    수렴한다. 이 페이지에서는 두 단계가 왜 옳은지 보이고, 숫자로 따라가 보고, neighborhood가 얼마나 커야 하는지 유도한다.
                </p>}
            />

            <h2>{t("Choose Parent, Then Rewire", "부모 선택과 rewire")}</h2>
            <T
                en={<>
                    <p>
                        After the usual sample–nearest–steer step produces{" "}
                        <InlineMath math="q_{\text{new}}"/>, RRT* looks at every tree node
                        within a neighborhood radius and runs two passes:
                    </p>
                    <BlockMath math="\begin{gathered} \text{parent}(q_{\text{new}}) = \arg\min_{v \in N} \bigl(\mathrm{cost}(v) + \lVert v - q_{\text{new}} \rVert\bigr) \\[6pt] \mathrm{cost}(u) \leftarrow \mathrm{cost}(q_{\text{new}}) + \lVert q_{\text{new}} - u \rVert \;\;\text{if cheaper} \end{gathered}"/>
                    <Terms items={[
                        ["q_{\\text{new}}", "the newly steered node being inserted"],
                        ["N", <>the neighborhood: tree nodes within the near radius of <InlineMath math="q_{\text{new}}"/> (feasible motions only)</>],
                        ["\\mathrm{cost}(v)", <>accumulated path cost from the start to <InlineMath math="v"/> through the tree</>],
                        ["u \\in N", <><strong>new in RRT*</strong> (rewire): any neighbor that gets cheaper by routing through <InlineMath math="q_{\text{new}}"/> is re-parented to it, and the saving propagates down its whole subtree</>],
                    ]}/>
                    <p>
                        Choose-parent connects the new node as cheaply as possible, and
                        rewire uses the new node to improve paths that already exist. Neither
                        pass looks beyond the neighborhood, but over many iterations they
                        straighten whole routes. In the sandbox the path gets shorter as the
                        budget grows.
                    </p>
                </>}
                ko={<>
                    <p>
                        RRT와 같은 sample–nearest–steer 단계로{" "}
                        <InlineMath math="q_{\text{new}}"/>를 만든 뒤, RRT*는 neighborhood 반경 안의
                        트리 노드를 모두 살펴 두 단계를 차례로 수행한다:
                    </p>
                    <BlockMath math="\begin{gathered} \text{parent}(q_{\text{new}}) = \arg\min_{v \in N} \bigl(\mathrm{cost}(v) + \lVert v - q_{\text{new}} \rVert\bigr) \\[6pt] \mathrm{cost}(u) \leftarrow \mathrm{cost}(q_{\text{new}}) + \lVert q_{\text{new}} - u \rVert \;\;\text{(더 싸지면)} \end{gathered}"/>
                    <Terms items={[
                        ["q_{\\text{new}}", "방금 steer 되어 삽입되는 새 노드"],
                        ["N", <>neighborhood. <InlineMath math="q_{\text{new}}"/>의 near 반경 안 트리 노드들 (이동이 실행 가능한 것만)</>],
                        ["\\mathrm{cost}(v)", <>트리를 따라 시작→<InlineMath math="v"/>까지 누적된 경로 비용</>],
                        ["u \\in N", <><strong>새로 추가된 단계</strong> (rewire): <InlineMath math="q_{\text{new}}"/>를 거칠 때 더 싸지는 이웃은 부모를 그쪽으로 바꾼다. 줄어든 비용은 그 부분 트리 전체에 전파된다</>],
                    ]}/>
                    <p>
                        choose-parent는 새 노드를 가능한 한 싸게 연결하고, rewire는 새 노드를
                        이용해 이미 있던 경로를 개선한다. 두 단계 모두 neighborhood 안만 보지만, 여러
                        번 쌓이면 경로 전체가 펴진다. sandbox에서 예산을 키우면 경로가 짧아지는
                        것을 볼 수 있다.
                    </p>
                </>}
            />
            <h3>{t("One insertion by hand", "손으로 계산하는 삽입 한 번")}</h3>
            <T
                en={<p>
                    The tree is a single chain without obstacles: root <InlineMath math="0 = (0,0)"/>,
                    then <InlineMath math="1 = (1,1)"/>, <InlineMath math="2 = (2,0)"/> and <InlineMath math="3 = (3,1)"/>.
                    Every edge has length <InlineMath math="\sqrt 2"/>, so the costs are 0, 1.414, 2.828 and
                    4.243. Now <InlineMath math="q_{\text{new}} = (1.5, 0)"/> is inserted with near radius
                    2, which includes all four nodes. The nearest node is 2.
                </p>}
                ko={<p>
                    장애물이 없고 트리는 한 줄로 이어져 있다.
                    뿌리 <InlineMath math="0 = (0,0)"/> 다음에 <InlineMath math="1 = (1,1)"/>, <InlineMath math="2 = (2,0)"/>, <InlineMath math="3 = (3,1)"/>이
                    차례로 붙는다. edge 길이는 모두 <InlineMath math="\sqrt 2"/>이므로 비용은 0, 1.414, 2.828, 4.243이다. 여기에
                    near 반경 2로 <InlineMath math="q_{\text{new}} = (1.5, 0)"/>을 삽입한다. 네 노드가 모두 반경 안에 있고
                    nearest 노드는 2다.
                </p>}
            />
            <table>
                <thead>
                <tr><th>{t("Node v", "노드 v")}</th><th>‖v − q_new‖</th><th>cost(v) + ‖v − q_new‖</th><th>cost(q_new) + ‖q_new − v‖</th><th>{t("cost(v) before → after", "cost(v) 이전 → 이후")}</th></tr>
                </thead>
                <tbody>
                <tr><td>0</td><td>1.500</td><td><strong>1.500</strong></td><td>{t("parent", "부모")}</td><td>0</td></tr>
                <tr><td>1</td><td>1.118</td><td>2.532</td><td>2.618</td><td>1.414 → 1.414</td></tr>
                <tr><td>2</td><td>0.500</td><td>3.328</td><td><strong>2.000</strong></td><td>2.828 →
                2.000</td></tr>
                <tr><td>3</td><td>1.803</td><td>6.045</td><td><strong>3.303</strong></td><td>4.243 → 3.414 →
                3.303</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    Choose-parent takes the minimum of the third column, node 0, although node 2 was
                    nearest. RRT would have used node 2 and given the new node cost 3.328 instead of 1.5.
                    Rewire then compares the fourth column with the current costs. Node 1 keeps its parent.
                    Node 2 moves under <InlineMath math="q_{\text{new}}"/>, and its descendant 3 immediately
                    drops by the same 0.828 to 3.414. Node 3 is compared with this updated value and moves
                    too, since 3.303 is lower. The parents are now 0
                    for <InlineMath math="q_{\text{new}}"/> and 1,
                    and <InlineMath math="q_{\text{new}}"/> for 2 and 3.
                </p>}
                ko={<p>
                    choose-parent는 셋째 열의 최솟값인 노드 0을 고른다. nearest는 노드 2였다. RRT라면 노드 2를 부모로 써서 새 노드의 비용이 1.5가
                    아니라 3.328이 된다. rewire는 넷째 열을 현재 비용과 비교한다. 노드 1은 부모가 그대로다. 노드
                    2는 <InlineMath math="q_{\text{new}}"/> 아래로 옮겨 가고, 그 후손인 노드 3의 비용도 같은 0.828만큼 줄어 3.414가
                    된다. 노드 3은 이 갱신된 값과 비교하는데 3.303이 더 작으므로 역시 옮겨 간다.
                    결과적으로 <InlineMath math="q_{\text{new}}"/>과 1의 부모는 0이고, 2와 3의
                    부모는 <InlineMath math="q_{\text{new}}"/>이다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Asymptotically optimal</strong>: path cost converges to the
                        optimum, provided the near radius does not shrink too fast and its constant is large enough. Karaman and
                        Frazzoli (2011) gave the rate{" "}
                        <InlineMath math="(\log n / n)^{1/d}"/>, but Solovey et al. (2020) found a
                        gap in that proof and proved convergence for the slower rate{" "}
                        <InlineMath math="(\log n / n)^{1/(d+1)}"/>. Whether{" "}
                        <InlineMath math="1/d"/> is enough is still open. A constant radius is
                        larger than both for large <InlineMath math="n"/>, and this repository uses
                        one by default because its maps are small.</li>
                    <li><strong>Anytime</strong>: the current goal path improves whenever a
                        cheaper connection appears. The player's solution counter shows each
                        improvement.</li>
                    <li><strong>Probabilistically complete</strong>, like RRT.</li>
                    <li><strong>Cost</strong>: each iteration runs one nearest query and a
                        near-set scan. Choose-parent and rewire each add up to{" "}
                        <InlineMath math="|N|"/> collision checks. With a fixed
radius <InlineMath math="r"/>, <InlineMath math="|N|"/> grows in proportion to <InlineMath math="n"/>:
at <InlineMath math="r = 1.5"/> m on 100 m² it is about 71 at 1000 nodes and 565 at 8000. Sorting the
candidates by cost and stopping at the first free one saves most checks in choose-parent. The code here
checks every neighbor.</li>
                    <li><strong>Goal handling</strong>: the goal never enters the tree, so it
                        cannot become a rewire candidate. The best path is recorded when a new node enters the goal region. If a
later rewire shortens the path to an older node there, the recorded cost is not updated until another node
reaches the goal, so the reported cost can lag slightly behind the tree.</li>
                </ul>}
                ko={<ul>
                    <li><strong>asymptotically optimal</strong>: near 반경이 너무 빨리 줄지 않고 그 상수가 충분히 크면 경로 비용이
                        최적으로 수렴한다. Karaman과 Frazzoli(2011)는 반경이{" "}
                        <InlineMath math="(\log n / n)^{1/d}"/>에 비례하면 된다고 했다. 그러나 Solovey
                        et al.(2020)이 그 증명의 빈틈을 찾았고, 더 천천히 줄어드는{" "}
                        <InlineMath math="(\log n / n)^{1/(d+1)}"/>에서 수렴을 증명했다.{" "}
                        <InlineMath math="1/d"/>로도 충분한지는 아직 밝혀지지 않았다. 상수 반경은{" "}
                        <InlineMath math="n"/>이 크면 두 반경보다 크다. 이 저장소는 맵이 작아서 상수
                        반경을 기본값으로 쓴다.</li>
                    <li><strong>Anytime</strong>: 더 싼 연결이 나타날 때마다 goal 경로가
                        갱신된다. 플레이어의 해 카운터로 갱신 횟수를 볼 수 있다.</li>
                    <li>RRT처럼 <strong>probabilistically complete</strong>다.</li>
                    <li><strong>비용</strong>: 반복마다 nearest query 한 번과 near 집합 스캔이
                        든다. choose-parent와 rewire는 collision checking을 각각 최대{" "}
                        <InlineMath math="|N|"/>회 더한다. 고정
반경 <InlineMath math="r"/>에서 <InlineMath math="|N|"/>은 <InlineMath math="n"/>에 비례해 늘어난다. 100
m²에서 <InlineMath math="r = 1.5"/> m이면 노드 1000개에서 약 71, 8000개에서 약 565다. 후보를 비용순으로 정렬하고 충돌이 없는 첫 후보에서 멈추면
choose-parent의 검사를 대부분 아낄 수 있다. 이 저장소의 코드는 모든 이웃을 검사한다.</li>
                    <li><strong>goal 처리</strong>: goal은 트리에 넣지 않는다. 넣으면 rewire
                        후보가 되기 때문이다. 최선 경로는 새 노드가 goal 영역에 들어올 때 기록한다. 그 뒤 rewire가 이미 goal 영역에 있던 노드의 경로를 줄여도, 다른 노드가 goal에 닿기 전에는
기록된 비용이 갱신되지 않는다. 그래서 보고되는 비용이 트리의 실제 비용보다 조금 클 수 있다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    RRT's loop with two added passes. Instead of returning early, it keeps
                    the best solution found so far:
                </p>}
                ko={<p>
                    RRT의 루프에 두 단계가 추가된다. 경로를 찾아도 바로 반환하지 않고 현재
                    최선의 해를 유지한다:
                </p>}
            />
            <Pseudocode code={`tree ← {start};  best ← ∞
repeat max_iterations times:
    q_rand ← goal with probability p, else uniform sample
    q_new ← steer(nearest(q_rand), q_rand, η);  skip if blocked
    N ← tree nodes within near radius of q_new                # 1
    parent ← argmin over feasible v ∈ N of cost(v) + ‖v−q_new‖  # 2
    add q_new under parent
    for u ∈ N:                                                # 3
        if cost(q_new) + ‖q_new−u‖ < cost(u) and motion free:
            re-parent u under q_new;  propagate to u's subtree
    if q_new reaches goal region and beats best:              # 4
        best ← that cost;  publish improved path`}/>
            <T
                en={<ol>
                    <li>Both passes work on this neighborhood. The radius is fixed here. A
                        radius that shrinks as <InlineMath math="(\log n / n)^{1/(d+1)}"/> also
                        works.</li>
                    <li>Choose-parent: the nearest node produced the new node, but a farther
                        neighbor may offer a cheaper route from the start.</li>
                    <li>Rewire: the same comparison in the other direction. A common
                        implementation bug is to skip propagating the change to descendants.
                        Their costs then go stale and optimality is lost.</li>
                    <li>There is no early return. The loop runs its full budget, and
                        reaching the goal only updates the best solution.</li>
                </ol>}
                ko={<ol>
                    <li>두 단계는 모두 이 neighborhood 안에서 이루어진다. 여기서는 고정 반경을 쓰지만,{" "}
                        <InlineMath math="(\log n / n)^{1/(d+1)}"/>에 비례해 줄어드는 반경을 써도
                        된다.</li>
                    <li>choose-parent: 새 노드는 nearest 노드에서 뻗어 나왔지만, 더 먼 이웃을
                        거치는 편이 시작점에서 더 쌀 수 있다.</li>
                    <li>rewire: 같은 비교를 반대 방향으로 한다. 후손의 비용 갱신을 빼먹는
                        것이 흔한 구현 버그다. 그러면 부분 트리의 비용이 낡은 값으로 남아
                        최적성이 깨진다.</li>
                    <li>조기 반환이 없다. 루프는 예산을 끝까지 쓰고, goal에 닿으면 현재
                        최선의 해만 갱신한다.</li>
                </ol>}
            />
            <Proof title={t("Rewiring keeps a valid tree and never raises a cost", "rewire 뒤에도 트리가 유지되고 비용은 늘지 않는다")}>
                <T
                    en={<>
                        <p>
                            <strong>Invariant.</strong> Before the pass the graph is a tree rooted at the
                            start, and <InlineMath math="\mathrm{cost}(v)"/> equals the length of the tree
                            path to <InlineMath math="v"/> for every node. The only operation that could
                            break the tree is
                            moving <InlineMath math="u"/> under <InlineMath math="q_{\text{new}}"/> when <InlineMath math="u"/> is
                            an ancestor of <InlineMath math="q_{\text{new}}"/>, because that closes a cycle.
                            Suppose <InlineMath math="u"/> is an ancestor. Then the invariant and the rewire
                            condition give
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>불변식.</strong> 단계를 시작할 때 그래프는 시작점을 뿌리로 하는 트리이고, 모든
                            노드에서 <InlineMath math="\mathrm{cost}(v)"/>는 트리 경로의 길이와 같다. 트리를 깨뜨릴 수 있는
                            경우는 <InlineMath math="u"/>가 <InlineMath math="q_{\text{new}}"/>의
                            조상인데 <InlineMath math="u"/>를 <InlineMath math="q_{\text{new}}"/> 아래로 옮기는 것뿐이다.
                            그러면 cycle이 생긴다. <InlineMath math="u"/>가 조상이라고 하자. 불변식과 rewire 조건에서 다음을 얻는다.
                        </p>
                    </>}
                />
                <BlockMath math="\begin{aligned} \mathrm{cost}(q_{\text{new}}) &= \mathrm{cost}(u) + \mathrm{len}(u \leadsto q_{\text{new}}) \ge \mathrm{cost}(u) \\ &> \mathrm{cost}(q_{\text{new}}) + \lVert q_{\text{new}} - u \rVert \ge \mathrm{cost}(q_{\text{new}}) \end{aligned}"/>
                <Terms items={[
                    ["u", t("the neighbor considered for rewiring", "rewire를 검토하는 이웃")],
                    ["q_{\\text{new}}", t("the node just inserted", "방금 삽입한 노드")],
                    ["\\mathrm{len}(u \\leadsto q_{\\text{new}})", t("length of the tree path from u to q_new", "u에서 q_new까지의 트리 경로 길이")],
                    ["\\mathrm{cost}(\\cdot)", t("length of the tree path from the start", "시작점에서 오는 트리 경로의 길이")],
                ]}/>
                <T
                    en={<p>
                        This is a contradiction, so an ancestor is never rewired and the graph stays a tree.
                        A rewired node gets a strictly lower cost, its descendants drop by the same amount,
                        and all other costs stay the same. The cost of every node is therefore
                        non-increasing over the whole run, and since costs are bounded below by the
                        straight-line distance from the start, each of them converges. The invariant also
                        explains the update of the subtree: the argument uses exact
                        costs. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        이는 모순이므로 조상이 rewire되는 일은 없고 그래프는 트리로 남는다. rewire된 노드의 비용은 엄밀히 줄고, 후손의 비용도 같은 만큼 줄며,
                        나머지 비용은 그대로다. 따라서 모든 노드의 비용은 실행 내내 늘어나지 않는다. 비용은 시작점에서의 직선거리보다 작아질 수 없으므로 각각 수렴한다.
                        부분 트리를 갱신해야 하는 이유도 이 불변식에 있다. 논증이 정확한 비용을 쓰기 때문이다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>
            <Proof title={t("Why rewiring must reach the subtree", "rewire가 부분 트리까지 내려가야 하는 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Re-parenting <InlineMath math="u"/>{" "}
                            changes its cost by{" "}
                            <InlineMath math="\Delta = \mathrm{cost}_{\text{new}}(u) - \mathrm{cost}_{\text{old}}(u) < 0"/>.
                            Every descendant <InlineMath math="w"/> reaches the start
                            through <InlineMath math="u"/>, so its true cost is
                        </p>
                        <BlockMath math="\mathrm{cost}(w) \;=\; \mathrm{cost}(u) + \mathrm{len}(u \leadsto w) \;\Rightarrow\; \mathrm{cost}(w) \text{ shifts by the same } \Delta"/>
                        <Terms items={[
                            ["u", "the neighbor that just got a cheaper parent"],
                            ["w", <>any descendant of <InlineMath math="u"/> in the tree</>],
                            ["\\mathrm{len}(u \\leadsto w)", <>tree-path length from <InlineMath math="u"/> down to <InlineMath math="w"/>, unchanged by the re-parenting</>],
                            ["\\Delta", "the (negative) cost change at u"],
                        ]}/>
                        <p>
                            If the descendants are not updated, every later choose-parent or
                            rewire comparison uses an overestimate for them. Cheaper routes
                            get rejected, and the convergence argument no longer applies. The
                            repository's tree stores children lists so that this propagation
                            can walk the subtree. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> <InlineMath math="u"/>의 부모를 바꾸면
                            비용이{" "}
                            <InlineMath math="\Delta = \mathrm{cost}_{\text{new}}(u) - \mathrm{cost}_{\text{old}}(u) < 0"/>만큼
                            변한다. 모든 후손 <InlineMath math="w"/>는{" "}
                            <InlineMath math="u"/>를 거쳐 시작에 닿으므로
                        </p>
                        <BlockMath math="\mathrm{cost}(w) \;=\; \mathrm{cost}(u) + \mathrm{len}(u \leadsto w) \;\Rightarrow\; \mathrm{cost}(w) \text{도 같은 } \Delta \text{만큼 이동}"/>
                        <Terms items={[
                            ["u", "방금 더 싼 부모를 얻은 이웃"],
                            ["w", <>트리에서 <InlineMath math="u"/>의 임의의 후손</>],
                            ["\\mathrm{len}(u \\leadsto w)", <><InlineMath math="u"/>에서 <InlineMath math="w"/>까지의 트리 경로 길이. 부모 교체로 변하지 않는다</>],
                            ["\\Delta", "u에서의 (음수) 비용 변화"],
                        ]}/>
                        <p>
                            후손을 갱신하지 않으면 이후의 모든 choose-parent·rewire 비교가
                            후손에 대해 과대평가된 값을 쓴다. 더 싼 길이 기각되고, 수렴 논증도
                            더는 성립하지 않는다. 저장소의 트리가 children 목록을 저장하는 것은
                            이 전파를 위해서다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("How Large the Neighborhood Must Be", "Neighborhood는 얼마나 커야 하는가")}</h2>
            <T
                en={<>
                    <p>
                        The PRM* argument covers an almost optimal path with balls and asks for a sample in
                        each. Karaman and Frazzoli (2011) carried it over to RRT* with the
                        radius <InlineMath math="\min\{\gamma (\log n/n)^{1/d}, \eta\}"/>. PRM* tests every
                        near pair on the finished sample set, so the order in which samples arrive is
                        irrelevant. RRT* tests an edge only when its later end is inserted. Suppose
                        sample <InlineMath math="y_{j+1}"/> arrives first, then <InlineMath math="y_j"/>,
                        while <InlineMath math="y_j"/> still has a poor cost, so
                        that <InlineMath math="y_{j+1}"/> is not rewired through it. If the cost
                        of <InlineMath math="y_j"/> drops later, the edge between them is not tested again.
                        A chain of samples is therefore only guaranteed to be used if its samples
                        arrive <em>in order along the path</em>. Solovey et al. (2020) identified this gap.
                        They also point out that the inserted nodes are steered points and not uniform
                        samples.
                    </p>
                    <p>
                        <strong>What order costs.</strong> Use the balls of the PRM* page:
                        radius <InlineMath math="q = r/(2+\theta)"/>, spacing <InlineMath math="\theta q"/>,
                        and <InlineMath math="M \approx c/(\theta q)"/> of them on a path of
                        length <InlineMath math="c"/>. Set aside a fraction <InlineMath math="\mu"/> of the
                        iterations for the tree to spread until every sample is reached by steering, and
                        divide the rest into <InlineMath math="M"/> consecutive windows
                        of <InlineMath math="(1-\mu)n/M"/> samples. Require that a sample of
                        window <InlineMath math="j"/> lands in ball <InlineMath math="j"/>. When this
                        happens, choose-parent
                        gives <InlineMath math="\mathrm{cost}(y_{j}) \le \mathrm{cost}(y_{j-1}) + \lVert y_{j-1} - y_j \rVert"/> for
                        each <InlineMath math="j"/>, and summing over <InlineMath math="j"/> bounds the cost
                        at the goal by the length of the chain. The probability that
                        window <InlineMath math="j"/> misses its ball is at most
                    </p>
                </>}
                ko={<>
                    <p>
                        PRM*의 논증은 거의 최적인 경로를 공으로 덮고 공마다 sample이 있기를 요구한다. Karaman과 Frazzoli(2011)는 이 논증을
                        반경 <InlineMath math="\min\{\gamma (\log n/n)^{1/d}, \eta\}"/>의 RRT*에 그대로 적용했다. PRM*는
                        sample이 모두 정해진 뒤 가까운 쌍을 전부 검사하므로 sample이 온 순서와 무관하다. RRT*는 edge의 두 끝 중 나중 것이 삽입될 때 한
                        번만 검사한다. <InlineMath math="y_{j+1}"/>이 먼저 오고 <InlineMath math="y_j"/>가 나중에 왔는데,
                        그때 <InlineMath math="y_j"/>의 비용이 아직 높아 <InlineMath math="y_{j+1}"/>이 rewire되지 않았다고
                        하자. 이후 <InlineMath math="y_j"/>의 비용이 내려가도 둘 사이의 edge는 다시 검사되지 않는다. 그래서 sample의 열이
                        경로로 쓰인다는 보장은 sample이 <em>경로를 따라 순서대로</em> 올 때만 있다. Solovey et al.(2020)이 이 빈틈을 지적했다.
                        삽입되는 노드가 균일 sample이 아니라 steer된 점이라는 문제도 함께 지적했다.
                    </p>
                    <p>
                        <strong>순서를 요구할 때의 대가.</strong> PRM* 페이지의 공을 그대로 쓴다.
                        반지름은 <InlineMath math="q = r/(2+\theta)"/>, 간격은 <InlineMath math="\theta q"/>이고,
                        길이 <InlineMath math="c"/>인 경로 위에 <InlineMath math="M \approx c/(\theta q)"/>개가 있다.
                        반복의 비율 <InlineMath math="\mu"/>는 steer가 모든 sample에 닿을 만큼 트리가 퍼지는 데 쓰고, 나머지를
                        sample <InlineMath math="(1-\mu)n/M"/>개씩의 연속한 구간 <InlineMath math="M"/>개로
                        나눈다. <InlineMath math="j"/>번째 구간의 sample이 <InlineMath math="j"/>번째 공에 떨어지기를 요구한다.
                        그러면 choose-parent에 의해
                        각 <InlineMath math="j"/>에서 <InlineMath math="\mathrm{cost}(y_{j}) \le \mathrm{cost}(y_{j-1}) + \lVert y_{j-1} - y_j \rVert"/>이고, <InlineMath math="j"/>에
                        대해 더하면 goal에서의 비용은 이 열의 길이를 넘지 않는다. <InlineMath math="j"/>번째 구간이 공을 놓칠 확률은 다음 값 이하다.
                    </p>
                </>}
            />
            <BlockMath math="\exp\!\left(-\frac{(1-\mu)n}{M}\cdot\frac{\zeta_d q^d}{|F|}\right) = \exp\!\left(-\frac{(1-\mu)\,\theta\,\zeta_d}{c\,|F|}\; n\, q^{\,d+1}\right)"/>
            <Terms items={[
                ["(1-\\mu)n/M", t("number of samples in one window", "구간 하나의 sample 수")],
                ["\\zeta_d q^d / |F|", t("probability that a uniform sample of the free space F hits a given ball. ζ_d is the volume of the unit ball", "free 공간 F의 균일 sample이 정해진 공에 떨어질 확률. ζ_d는 단위 공의 부피다")],
                ["M \\approx c/(\\theta q)", t("number of balls. It supplies the extra factor q", "공의 수. 여기서 q가 하나 더 곱해진다")],
                ["\\theta,\\ \\mu", t("proof parameters in (0, 1): spacing of the balls, and share of iterations set aside", "(0, 1)의 증명용 parameter. 공의 간격, 그리고 따로 떼어 둔 반복의 비율")],
            ]}/>
            <T
                en={<p>
                    PRM* had <InlineMath math="n q^d"/> in this place. The additional
                    factor <InlineMath math="q"/> comes from sharing the samples among the windows, and it
                    changes the exponent. For the probability to be a power
                    of <InlineMath math="n"/>, <InlineMath math="n\,r^{d+1}"/> must grow
                    like <InlineMath math="\log n"/>:
                </p>}
                ko={<p>
                    PRM*에서는 이 자리에 <InlineMath math="n q^d"/>가 있었다. sample을 구간끼리 나눠 쓰기
                    때문에 <InlineMath math="q"/>가 하나 더 곱해지고, 이것이 지수를 바꾼다. 확률이 <InlineMath math="n"/>의 거듭제곱이
                    되려면 <InlineMath math="n\,r^{d+1}"/>이 <InlineMath math="\log n"/>처럼 커져야 한다.
                </p>}
            />
            <BlockMath math="r_n = \gamma \left(\frac{\log n}{n}\right)^{\!\frac{1}{d+1}}, \qquad \gamma \;\ge\; (2+\theta)\left(\frac{(1+\varepsilon/4)\,c^*}{(d+1)\,\theta\,(1-\mu)} \cdot \frac{|F|}{\zeta_d}\right)^{\!\frac{1}{d+1}}"/>
            <Terms items={[
                ["r_n", <T en={<><strong>new term</strong>: near radius at tree size <InlineMath math="n"/></>} ko={<><strong>새로 추가된 항</strong>: 트리 크기가 <InlineMath math="n"/>일 때의 near 반경</>}/>],
                ["\\varepsilon", t("the returned cost is at most (1+ε)c* with probability tending to 1. The theorem allows ε in (0, 1), θ in (0, 1/4) and μ in (0, 1)", "반환 비용이 (1+ε)c* 이하일 확률이 1로 간다. 정리는 ε ∈ (0, 1), θ ∈ (0, 1/4), μ ∈ (0, 1)을 허용한다")],
                ["c^*", t("cost of an optimal path", "최적 경로의 비용")],
                ["|F|,\\ \\zeta_d", t("volume of the free space and of the unit ball", "free 공간과 단위 공의 부피")],
                ["d", t("dimension", "차원")],
            ]}/>
            <T
                en={<>
                    <p>
                        The constant follows from the same line. With this <InlineMath math="r_n"/> the
                        probability becomes <InlineMath math="n^{-A}"/>, and the union bound
                        over <InlineMath math="M = O((n/\log n)^{1/(d+1)})"/> windows tends to zero
                        when <InlineMath math="A \ge 1/(d+1)"/>. Solving
                        for <InlineMath math="\gamma"/> with <InlineMath math="c = (1+\varepsilon/4)c^*"/> gives
                        the stated bound, which is Theorem 1 of Solovey et al. (2020). It is a sufficient
                        condition. Whether the smaller exponent <InlineMath math="1/d"/> also suffices
                        remains open.
                    </p>
                    <p>
                        <strong>Numbers.</strong> For <InlineMath math="d = 2"/>, <InlineMath math="|F| = 100"/> m², <InlineMath math="c^* = 12"/> m
                        and <InlineMath math="\theta \to 1/4"/>, <InlineMath math="\varepsilon, \mu \to 0"/>,
                        the bound is about 18. At <InlineMath math="n = 8000"/> we
                        have <InlineMath math="(\ln n/n)^{1/3} = 0.104"/>, so the radius is about 1.9 m. The
                        shrinking mode of this repository uses <InlineMath math="\gamma = 2"/> by default,
                        far below the bound. Its radius at <InlineMath math="n = 8000"/> is 0.21 m, less
                        than the step size 0.5 m, and most neighborhoods then contain no useful node. The
                        table shows the effect on the sandbox map (seeds 1 to
                        20, <InlineMath math="\eta = 0.5"/>). Here the free area is 384, the shortest path
                        around the block has length <InlineMath math="2\sqrt{9.5^2 + 5.5^2} = 21.95"/>, and
                        the bound is about 34.
                    </p>
                </>}
                ko={<>
                    <p>
                        상수도 같은 식에서 나온다. 이 <InlineMath math="r_n"/>을 쓰면 확률은 <InlineMath math="n^{-A}"/>이 되고,
                        구간 <InlineMath math="M = O((n/\log n)^{1/(d+1)})"/>개에 대한 union
                        bound는 <InlineMath math="A \ge 1/(d+1)"/>이면 0으로
                        간다. <InlineMath math="c = (1+\varepsilon/4)c^*"/>로 두고 <InlineMath math="\gamma"/>에
                        대해 풀면 위의 조건이 된다. Solovey et al.(2020)의 Theorem 1이다. 이것은 충분조건이고, 더 작은
                        지수 <InlineMath math="1/d"/>로도 충분한지는 아직 알려지지 않았다.
                    </p>
                    <p>
                        <strong>수치.</strong> <InlineMath math="d = 2"/>, <InlineMath math="|F| = 100"/> m², <InlineMath math="c^* = 12"/> m이고 <InlineMath math="\theta \to 1/4"/>, <InlineMath math="\varepsilon, \mu \to 0"/>이면
                        하한은 약
                        18이다. <InlineMath math="n = 8000"/>에서 <InlineMath math="(\ln n/n)^{1/3} = 0.104"/>이므로
                        반경은 약 1.9 m다. 이 저장소의 shrinking 모드는 기본값이 <InlineMath math="\gamma = 2"/>로 이 하한보다 훨씬
                        작다. <InlineMath math="n = 8000"/>에서 반경이 0.21 m로 step size 0.5 m보다 작아, neighborhood에
                        쓸 만한 노드가 거의 없다. 표는 sandbox 맵에서의 영향을 보여 준다(seed
                        1–20, <InlineMath math="\eta = 0.5"/>). 이 맵의 free 넓이는 384이고, 블록을 돌아가는 최단 경로의
                        길이는 <InlineMath math="2\sqrt{9.5^2 + 5.5^2} = 21.95"/>이며, 하한은 약 34다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("Planner", "Planner")}</th><th>{t("radius at n = 800 → 2000", "n = 800 → 2000에서의 반경")}</th><th>{t("mean cost, 800 iterations", "평균 비용, 800회")}</th><th>{t("mean cost, 2000 iterations", "평균 비용, 2000회")}</th></tr>
                </thead>
                <tbody>
                <tr><td>{t("RRT, first path", "RRT, 첫 경로")}</td><td>–</td><td>27.48</td><td>27.48</td></tr>
                <tr><td>{t("RRT*, shrinking, γ = 2", "RRT*, shrinking, γ = 2")}</td><td>0.41 → 0.31</td><td>25.88</td><td>25.86</td></tr>
                <tr><td>{t("RRT*, fixed", "RRT*, 고정")}</td><td>1.5</td><td>23.15</td><td>22.21</td></tr>
                <tr><td>{t("RRT*, shrinking, γ = 36", "RRT*, shrinking, γ = 36")}</td><td>7.30 → 5.62</td><td>22.05</td><td>22.02</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    With <InlineMath math="\gamma = 2"/> the additional 1200 iterations change almost
                    nothing, so the rewiring steps are present but the optimality is not. A constant above
                    the bound converges quickly, at the price of neighborhoods that contain a large part of
                    the tree. A fixed radius is a practical compromise at small <InlineMath math="n"/>. It
                    exceeds <InlineMath math="r_n"/> for large <InlineMath math="n"/> and so keeps the
                    guarantee, while <InlineMath math="|N|"/> grows linearly.
                </p>}
                ko={<p>
                    <InlineMath math="\gamma = 2"/>에서는 반복을 1200번 더 해도 거의 변하지 않는다. rewire 단계는 있지만 최적성은 없는
                    셈이다. 하한보다 큰 상수는 빨리 수렴하는 대신 neighborhood에 트리의 상당 부분이 들어온다. <InlineMath math="n"/>이 작을 때는
                    고정 반경이 실용적인 절충이다. <InlineMath math="n"/>이 커지면 <InlineMath math="r_n"/>보다 크므로 보장이
                    유지되지만, <InlineMath math="|N|"/>은 선형으로 늘어난다.
                </p>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox map is nearly empty. The optimal path is almost a straight
                    diagonal past one block, so convergence is easy to see. Raise the budget
                    from 800 to 5000 iterations and the red path approaches the shortest path around the block, which has length
21.95, while the dashed RRT path does not change. The solution counter goes
                    up with each improvement. The replay below is the repository demo, where
                    rewiring keeps reshaping the tree after the first path appears.
                </p>}
                ko={<p>
                    sandbox 맵은 거의 비어 있다. 최적 경로가 블록 하나를 스치는 대각선에 가까워
                    수렴하는 모습을 보기 쉽다. 예산을 800에서 5000 반복으로 올리면 빨간 경로는
                    블록을 돌아가는 최단 경로(길이 21.95)에 가까워지지만 점선으로 그린 RRT 경로는 변하지 않는다. 개선이
                    있을 때마다 해 카운터가 올라간다. 아래 replay는 저장소 demo다. 첫 경로가
                    나온 뒤에도 rewire가 트리를 계속 바꾼다.
                </p>}
            />
            <RrtStarSandbox/>
            <TraceReplay algo="rrt_star" maps={["open01", "maze01"]} label={t(
                "Traces from the repository's RRT* demo. The tree keeps rewiring after the first solution, and the path improves in steps",
                "저장소 RRT* demo의 trace. 첫 해 이후에도 트리가 계속 rewire되고, 경로가 계단식으로 좋아진다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    Choose-parent and rewire live in the shared sampling module, and Informed
                    RRT* and Fast-RRT reuse them. The planner file contains the loop and the
                    tracking of the best solution. The full source follows.
                </p>}
                ko={<p>
                    choose-parent와 rewire는 공유 sampling 모듈에 있고, Informed RRT*와
                    Fast-RRT도 이를 재사용한다. planner 파일에는 루프와 최선의 해를 추적하는
                    부분이 있다. 전체 코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/rrt_star.py",
                            code: rrtStarPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/rrt_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/rrt_star.cpp",
                            code: rrtStarCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/rrt_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete RRT* implementation, embedded from the repository sources",
                    "RRT* 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    S. Karaman, E. Frazzoli,{" "}
                    <a href="https://doi.org/10.1177/0278364911406761" target="_blank"
                       rel="noopener noreferrer">
                        <em>Sampling-based Algorithms for Optimal Motion Planning</em>
                    </a>,
                    The International Journal of Robotics Research, 2011.
                </li>
                <li>
                    K. Solovey, L. Janson, E. Schmerling, E. Frazzoli, M. Pavone,{" "}
                    <a href="https://doi.org/10.1109/ICRA40945.2020.9196553" target="_blank"
                       rel="noopener noreferrer">
                        <em>Revisiting the Asymptotic Optimality of RRT*</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation (ICRA), 2020.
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

export default RrtStar
