import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import RrtSandbox from "../../../../components/panels/global/rrt/RrtSandbox";
import rrtPy from "../../../../../../python/navigation/global_planning/sampling/rrt.py?raw";
import samplingPy from "../../../../../../python/navigation/global_planning/sampling/_sampling.py?raw";
import rrtCpp from "../../../../../../cpp/src/global_planning/sampling/rrt.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Rrt = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    PRM builds a roadmap first and answers queries on it afterwards. RRT
                    (LaValle, 1998) skips the roadmap. It <em>grows</em> a tree out of the
                    start, one collision-checked step at a time, and stops as soon as a branch
                    reaches the goal. There is no separate query phase. Each extension is a
                    local, incremental step that also works with dynamics, which is why RRT
                    became a standard choice for single-query and kinodynamic planning.
                </p>}
                ko={<p>
                    PRM은 roadmap을 먼저 만들고 그 위에서 query에 답한다. RRT(LaValle, 1998)는
                    roadmap을 만들지 않는다. 시작점에서 collision checking을 통과한 스텝을 하나씩 붙여
                    트리를 <em>키우고</em>, 가지 하나가 goal에 닿으면 멈춘다. query 단계가 따로
                    없다. 확장 하나하나가 국소적이고 점진적이어서 dynamics 제약과도 잘 맞는다.
                    그래서 RRT는 single-query와 kinodynamic planning에서 널리 쓰인다.
                </p>}
            />

            <h2>{t("Voronoi Bias", "Voronoi bias")}</h2>
            <T
                en={<>
                    <p>
                        Each iteration draws a uniform random state and extends the{" "}
                        <em>nearest</em> tree node one step <InlineMath math="\eta"/> toward
                        it. A node is chosen when the sample lands in its Voronoi cell, so
                    </p>
                    <BlockMath math="\Pr[\text{node } v \text{ is extended}] \;=\; \frac{\mu(\mathrm{Vor}(v))}{\mu(X)}"/>
                    <Terms items={[
                        ["v", "a node of the tree"],
                        ["\\mathrm{Vor}(v)", <>the Voronoi cell of <InlineMath math="v"/>: the region of states closer to <InlineMath math="v"/> than to any other tree node</>],
                        ["\\mu(\\cdot)", "area (volume) of a region"],
                        ["X", "the sampling domain (the whole state space)"],
                    ]}/>
                    <p>
                        Nodes on the frontier of the explored region have large Voronoi cells,
                        so the tree tends to grow <em>toward unexplored space</em>. This is the
                        "rapidly-exploring" in the name. A small goal bias (draw the goal
                        itself with probability <InlineMath math="p"/>) helps the tree finish.
                        In the sandbox's bug trap, a bias of 0.05 cuts the average iteration
                        count to less than half.
                    </p>
                </>}
                ko={<>
                    <p>
                        매 반복은 무작위 상태를 균일하게 하나 뽑고, 트리에서{" "}
                        <em>가장 가까운</em> 노드를 그쪽으로 한 스텝{" "}
                        <InlineMath math="\eta"/>만큼 늘인다. sample이 어떤 노드의 Voronoi 셀에
                        떨어지면 그 노드가 뽑히므로
                    </p>
                    <BlockMath math="\Pr[\text{노드 } v \text{가 확장됨}] \;=\; \frac{\mu(\mathrm{Vor}(v))}{\mu(X)}"/>
                    <Terms items={[
                        ["v", "트리의 노드 하나"],
                        ["\\mathrm{Vor}(v)", <><InlineMath math="v"/>의 Voronoi 셀. 다른 어떤 트리 노드보다 <InlineMath math="v"/>에 가까운 상태들의 영역</>],
                        ["\\mu(\\cdot)", "영역의 넓이(부피)"],
                        ["X", "sample을 뽑는 정의역 (상태 공간 전체)"],
                    ]}/>
                    <p>
                        탐사된 영역의 가장자리에 있는 노드는 Voronoi 셀이 크다. 그래서 트리는{" "}
                        <em>아직 탐사하지 않은 쪽으로</em> 자라는 경향이 있다. 이름의
                        "rapidly-exploring"이 이 성질을 가리킨다. 여기에 작은 goal bias(확률{" "}
                        <InlineMath math="p"/>로 goal 자체를 sample로 뽑기)를 더하면 goal에 더
                        빨리 닿는다. sandbox의 bug trap에서는 bias 0.05가 평균 반복 수를 절반
                        이하로 줄인다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Probabilistically complete</strong>: the tree's vertex
                        distribution converges toward the sampling distribution, so any
                        reachable region is eventually entered.</li>
                    <li><strong>Not optimal, even asymptotically</strong>: Karaman &amp;
                        Frazzoli (2011) proved that the cost of the best path in the RRT tree
                        converges almost surely to a <em>suboptimal</em> value. More samples do
                        not straighten the jagged path. RRT* fixes this.</li>
                    <li><strong>Single-query</strong>: the whole tree is rooted at this
                        start, so a new start needs a new tree.</li>
                    <li><strong>Cost</strong>: with the linear nearest-neighbor search used
                        here, iteration <InlineMath math="k"/> costs{" "}
                        <InlineMath math="O(k)"/> distance computations,{" "}
                        <InlineMath math="O(n^2)"/> in total. A k-d tree brings this down to
                        about <InlineMath math="O(n \log n)"/>.</li>
                </ul>}
                ko={<ul>
                    <li><strong>probabilistically complete</strong>: 트리 vertex의 분포가 sample 분포로
                        수렴하므로, 도달 가능한 영역에는 결국 들어간다.</li>
                    <li><strong>점근적으로도 최적이 아니다</strong>: Karaman &amp;
                        Frazzoli(2011)는 RRT 트리 안 최선 경로의 비용이 거의 확실히{" "}
                        <em>suboptimal</em> 값으로 수렴함을 증명했다. sample을 늘려도 삐죽삐죽한
                        경로는 펴지지 않는다. 이 문제를 RRT*가 고친다.</li>
                    <li><strong>Single-query</strong>: 트리 전체가 이 시작점에서 뻗어
                        나온다. 시작점이 바뀌면 트리를 새로 키워야 한다.</li>
                    <li><strong>비용</strong>: 여기서 쓰는 선형 nearest 탐색은 반복{" "}
                        <InlineMath math="k"/>에서 거리를 <InlineMath math="O(k)"/>번
                        계산하므로 총 <InlineMath math="O(n^2)"/>이다. k-d tree를 쓰면
                        대략 <InlineMath math="O(n \log n)"/>으로 내려간다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Each iteration does four things: sample, nearest, steer, check.
                </p>}
                ko={<p>
                    한 반복은 sample, nearest, steer, check 네 단계로 이루어진다.
                </p>}
            />
            <Pseudocode code={`tree ← {start}
repeat up to max_iterations:
    q_rand ← goal with probability p, else uniform sample     # 1
    q_near ← nearest tree node to q_rand                      # 2
    q_new ← steer(q_near, q_rand, η)                          # 3
    if motion q_near → q_new is collision-free:
        add q_new to tree with parent q_near
        if ‖q_new − goal‖ ≤ tolerance and motion to goal is free:
            add goal;  return path along parent links         # 4`}/>
            <T
                en={<ol>
                    <li>Goal bias: with probability <InlineMath math="p"/> the sample is the
                        goal itself, otherwise it is a uniform draw. Even 5% changes the search
                        noticeably.</li>
                    <li>Nearest in Euclidean distance. This step creates the Voronoi bias, and
                        it is also the one worth accelerating with a spatial index.</li>
                    <li>Steer caps the extension at <InlineMath math="\eta"/>. A distant sample
                        only sets the <em>direction</em>, and every new edge stays short enough
                        to collision-check cheaply.</li>
                    <li>Reaching the goal region ends the search immediately. The first
                        feasible path is returned as is, so nothing makes it optimal.</li>
                </ol>}
                ko={<ol>
                    <li>goal bias: 확률 <InlineMath math="p"/>로 goal 자체를, 아니면 균일
                        sample을 뽑는다. 5%만 줘도 탐색 양상이 눈에 띄게 달라진다.</li>
                    <li>유클리드 거리 기준 nearest. Voronoi bias가 여기서 생긴다. 공간
                        인덱스로 가속할 만한 단계이기도 하다.</li>
                    <li>steer는 확장 길이를 <InlineMath math="\eta"/>로 제한한다. 먼 sample은{" "}
                        <em>방향</em>만 정하고, 새 edge는 collision checking이 싸게 끝날 만큼 짧게
                        유지된다.</li>
                    <li>goal 반경에 닿으면 즉시 종료한다. 처음 찾은 경로를 그대로 반환하므로
                        최적이라는 보장이 없다.</li>
                </ol>}
            />
            <Proof title={t("Why exploration is 'rapid' (Voronoi bias)", "탐사가 '빠른' 이유 (Voronoi bias)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Uniform samples choose the node whose
                            Voronoi cell they land in. Early in the search the tree occupies
                            a small ball; every state outside it is closest to some frontier
                            node, so
                        </p>
                        <BlockMath math="\sum_{v \in \text{frontier}} \Pr[v \text{ extended}] \;\ge\; \frac{\mu(X \setminus \text{explored})}{\mu(X)} \;\approx\; 1"/>
                        <Terms items={[
                            ["\\text{frontier}", "tree nodes on the boundary of the explored region"],
                            ["X \\setminus \\text{explored}", "the part of the space not visited yet, which early on is almost everything"],
                            ["\\mu(\\cdot)", "area (volume) of a region"],
                        ]}/>
                        <p>
                            So nearly every iteration pushes the boundary outward instead of
                            refining the interior. Interior nodes have tiny Voronoi cells and
                            are rarely selected. The tree expands like a front, not like a
                            random walk. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 균일 sample은 자신이 떨어진 Voronoi 셀의
                            노드를 고른다. 탐색 초기에 트리는 작은 공 안에 있고, 그 밖의
                            모든 상태는 어떤 가장자리 노드에 가장 가까우므로
                        </p>
                        <BlockMath math="\sum_{v \in \text{frontier}} \Pr[v \text{ 확장}] \;\ge\; \frac{\mu(X \setminus \text{explored})}{\mu(X)} \;\approx\; 1"/>
                        <Terms items={[
                            ["\\text{frontier}", "탐사 영역 경계에 있는 트리 노드들"],
                            ["X \\setminus \\text{explored}", "아직 방문하지 않은 공간. 초기에는 거의 전부다"],
                            ["\\mu(\\cdot)", "영역의 넓이(부피)"],
                        ]}/>
                        <p>
                            따라서 거의 모든 반복이 내부를 다듬는 대신 경계를 바깥으로
                            민다. 내부 노드는 Voronoi 셀이 작아 거의 뽑히지 않는다. 트리는
                            random walk보다 frontier에 가까운 모양으로 퍼진다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox starts the tree inside a bug trap whose only exit faces away
                    from the goal. Pure exploration (bias 0) takes about two thousand
                    iterations to get out, and a 5% bias cuts that to less than half. A larger
                    η makes the tree advance in longer strides. The replay below shows the
                    repository demo on the benchmark maps.
                </p>}
                ko={<p>
                    sandbox의 트리는 유일한 출구가 goal 반대쪽으로 난 bug trap 안에서
                    시작한다. 순수 탐사(bias 0)로는 빠져나오는 데 평균 2천 번쯤 반복하고, 5%
                    bias를 주면 절반 이하로 줄어든다. η를 키우면 트리가 한 번에 더 멀리 뻗는다.
                    아래 replay는 벤치마크 맵에서 돌린 저장소 demo다.
                </p>}
            />
            <RrtSandbox/>
            <TraceReplay algo="rrt" maps={["open01", "maze01"]} label={t(
                "Traces from the repository's RRT demo. The tree fills the free space and stops at the first branch that touches the goal",
                "저장소 RRT demo의 trace. 트리가 free 공간을 채워 가다 goal에 닿는 첫 가지에서 멈춘다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The tree container lives in the shared sampling module. It stores parallel
                    arrays and can propagate a cost change through a subtree, which RRT*'s
                    rewiring needs later. RRT itself is just the loop above. The full source
                    follows.
                </p>}
                ko={<p>
                    트리 컨테이너는 공유 sampling 모듈에 있다. 병렬 배열로 되어 있고, 나중에
                    RRT*의 rewiring에 필요한 부분 트리 비용 전파도 지원한다. RRT 자체는 위의
                    루프가 전부다. 전체 코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/global_planning/sampling/rrt.py",
                                code: rrtPy,
                                href: `${REPO}/python/navigation/global_planning/sampling/rrt.py`,
                            },
                            {
                                name: "python/navigation/global_planning/sampling/_sampling.py",
                                code: samplingPy,
                                href: `${REPO}/python/navigation/global_planning/sampling/_sampling.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/rrt.cpp",
                            code: rrtCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/rrt.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete RRT implementation, embedded from the repository sources",
                    "RRT 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    S. M. LaValle,{" "}
                    <a href="https://msl.cs.illinois.edu/~lavalle/papers/Lav98c.pdf"
                       target="_blank" rel="noopener noreferrer">
                        <em>Rapidly-Exploring Random Trees: A New Tool for Path Planning</em>
                    </a>,
                    Technical Report TR 98-11, Iowa State University, 1998.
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

export default Rrt
