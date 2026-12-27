import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import RrtStarSandbox from "../../../../components/panels/global/rrt_star/RrtStarSandbox";
import rrtStarPy from "../../../../../../python/navigation/global_planning/sampling/rrt_star.py?raw";
import rrtStarCpp from "../../../../../../cpp/src/global_planning/sampling/rrt_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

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
                    two steps makes the path cost converge to the optimum.
                </p>}
                ko={<p>
                    RRT는 경로를 한 번 찾으면 더 개선하지 않는다. 첫 가지가 지나간 삐죽삐죽한
                    길이 그대로 최종 답이 된다. RRT*(Karaman &amp; Frazzoli, 2011)는 같은 성장
                    루프에 국소적인 단계 둘을 더한다. 새 노드는 먼저 neighborhood에서 비용이 가장 낮은
                    부모를 <em>고른다</em>. 그다음 자신을 거치면 더 싸지는 주변 노드가 있으면
                    그 노드의 부모가 된다. 이 두 단계를 반복하면 경로 비용이 최적으로
                    수렴한다.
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

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Asymptotically optimal</strong>: path cost converges to the
                        optimum, provided the near radius does not shrink too fast. Karaman and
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
                        <InlineMath math="|N|"/> collision checks. That is several times
                        RRT's work per sample, in exchange for path quality.</li>
                    <li><strong>Goal handling</strong>: the goal never enters the tree, so it
                        cannot become a rewire candidate. Only its best parent and cost are
                        tracked.</li>
                </ul>}
                ko={<ul>
                    <li><strong>asymptotically optimal</strong>: near 반경이 너무 빨리 줄지 않으면 경로 비용이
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
                        <InlineMath math="|N|"/>회 더한다. sample당 계산량이 RRT의 몇 배로
                        늘지만 대신 경로 품질이 좋아진다.</li>
                    <li><strong>goal 처리</strong>: goal은 트리에 넣지 않는다. 넣으면 rewire
                        후보가 되기 때문이다. 최선 부모와 비용만 추적한다.</li>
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

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox map is nearly empty. The optimal path is almost a straight
                    diagonal past one block, so convergence is easy to see. Raise the budget
                    from 800 to 5000 iterations and the red path approaches the straight-line
                    bound, while the dashed RRT path does not change. The solution counter goes
                    up with each improvement. The replay below is the repository demo, where
                    rewiring keeps reshaping the tree after the first path appears.
                </p>}
                ko={<p>
                    sandbox 맵은 거의 비어 있다. 최적 경로가 블록 하나를 스치는 대각선에 가까워
                    수렴하는 모습을 보기 쉽다. 예산을 800에서 5000 반복으로 올리면 빨간 경로는
                    직선 하한에 가까워지지만 점선으로 그린 RRT 경로는 변하지 않는다. 개선이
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
