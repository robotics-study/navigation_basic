import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import PrmSandbox from "../../../../components/panels/global/prm/PrmSandbox";
import prmPy from "../../../../../../python/navigation/global_planning/sampling/prm.py?raw";
import roadmapPy from "../../../../../../python/navigation/global_planning/sampling/_roadmap.py?raw";
import prmCpp from "../../../../../../cpp/src/global_planning/sampling/prm.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const Prm = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The planners so far searched a structure built from the map: a lattice of
                    cells, or the corners of obstacles. PRM (Kavraki, Švestka, Latombe &amp;
                    Overmars, 1996) belongs to the sampling-based family. It{" "}
                    <em>draws random points</em> in free space, connects the pairs that can see
                    each other, and leaves the rest to graph search. It needs no grid, so it
                    also applies to high-dimensional spaces. Once built, the roadmap can answer
                    many start–goal queries.
                </p>}
                ko={<p>
                    지금까지의 planner는 맵에서 만든 구조물, 곧 셀 grid나 장애물 모서리 위를
                    탐색했다. PRM(Kavraki, Švestka, Latombe &amp; Overmars, 1996)은 sampling
                    기반 계열에 속한다. free 공간에서 <em>무작위 점을 뽑고</em>, 서로 보이는
                    점끼리 잇고, 나머지는 그래프 탐색에 맡긴다. grid가 필요 없어서 고차원
                    공간에도 쓸 수 있다. 한 번 만든 roadmap은 여러 시작–목표 query에 재사용할 수
                    있다.
                </p>}
            />

            <h2>{t("Sample, Connect, Query", "sampling, 연결, query")}</h2>
            <T
                en={<>
                    <p>
                        PRM has three phases. <strong>Sample</strong>: draw uniform
                        random states, keep the collision-free ones as roadmap nodes.{" "}
                        <strong>Connect</strong>: for each node, try a straight collision-free
                        motion to every earlier node within a fixed{" "}
                        <InlineMath math="r"/>; feasible pairs become undirected edges weighted
                        by Euclidean length. <strong>Query</strong>: insert start and goal as
                        nodes, then run Dijkstra over the roadmap.
                    </p>
                    <p>
                        Because the samples are random, whether the roadmap connects two rooms
                        depends on whether samples happened to land on both sides of the
                        doorway:
                    </p>
                    <BlockMath math="\Pr[\text{no node in region } V] \;=\; \left(1 - \frac{\mu(V)}{\mu(C_{\text{free}})}\right)^{\!n}"/>
                    <Terms items={[
                        ["V", "the region that must be hit for connectivity, e.g. the neighborhood of a narrow doorway"],
                        ["\\mu(\\cdot)", "area (volume) of a region"],
                        ["C_{\\text{free}}", "the collision-free part of the state space, where samples are drawn uniformly"],
                        ["n", "number of samples in the roadmap"],
                    ]}/>
                    <p>
                        The failure probability decays exponentially in{" "}
                        <InlineMath math="n"/>, which gives probabilistic completeness. The
                        decay rate, however, is proportional to the passage's volume, so PRM
                        struggles with narrow passages. The sandbox below is built around one.
                    </p>
                </>}
                ko={<>
                    <p>
                        PRM은 세 단계로 이루어진다. <strong>Sample</strong>: 균일 무작위
                        상태를 뽑아 충돌 없는 것만 roadmap 노드로 남긴다.{" "}
                        <strong>Connect</strong>: 각 노드를 고정 반경 <InlineMath math="r"/>{" "}
                        안에 있는 앞선 노드들과 직선으로 이어 보고 충돌을 검사한다. 통과한
                        쌍은 유클리드 길이를 가중치로 갖는 무향 edge가 된다.{" "}
                        <strong>Query</strong>: 시작과 목표를 노드로 넣고 roadmap 위에서
                        Dijkstra를 돌린다.
                    </p>
                    <p>
                        sample이 무작위이므로, roadmap이 두 방을 이어 주는지는 sample이 문 양쪽에
                        떨어졌는지에 달려 있다:
                    </p>
                    <BlockMath math="\Pr[\text{영역 } V \text{에 노드 없음}] \;=\; \left(1 - \frac{\mu(V)}{\mu(C_{\text{free}})}\right)^{\!n}"/>
                    <Terms items={[
                        ["V", "연결되려면 sample이 꼭 떨어져야 하는 영역. 예를 들어 좁은 문 주변"],
                        ["\\mu(\\cdot)", "영역의 넓이(부피)"],
                        ["C_{\\text{free}}", "상태 공간의 충돌 없는 부분. sample은 여기서 균일하게 뽑힌다"],
                        ["n", "roadmap의 sample 수"],
                    ]}/>
                    <p>
                        실패 확률은 <InlineMath math="n"/>에 대해 지수적으로 줄어든다. 그래서
                        PRM은 probabilistically complete하다. 다만 감쇠율이 통로의 부피에 비례하므로 좁은
                        통로에는 약하다. 아래 sandbox는 좁은 통로가 하나 있는 맵이다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Probabilistically complete</strong>: if a path exists, the
                        probability of finding one goes to 1 as <InlineMath math="n"/> grows.
                        A finite roadmap can still miss it (try resampling in the
                        sandbox).</li>
                    <li><strong>Not optimal for finite <InlineMath math="n"/></strong>: the
                        answer is the shortest path <em>in the roadmap</em>, a polyline
                        through random points. The version here connects every pair within a
                        fixed <InlineMath math="r"/>, and its cost does converge to the optimum
                        as <InlineMath math="n"/> grows (Karaman &amp; Frazzoli, 2011, who call
                        it sPRM). The original 1996 algorithm skips edges inside an
                        already-connected component and lacks this property.</li>
                    <li><strong>Multi-query</strong>: sampling and connection do not depend
                        on start or goal, so one roadmap can serve many queries. The RRT
                        family is single-query.</li>
                    <li><strong>Cost</strong>: naive connection takes{" "}
                        <InlineMath math="O(n^2)"/> distance computations plus a collision
                        test per near pair. With a fixed <InlineMath math="r"/> the number of
                        edges also grows as <InlineMath math="\Theta(n^2)"/>, which PRM* (next
                        page) reduces by shrinking the radius. The query is a plain
                        Dijkstra.</li>
                </ul>}
                ko={<ul>
                    <li><strong>probabilistically complete</strong>: 경로가 존재하면 찾을 확률이{" "}
                        <InlineMath math="n"/>이 커질수록 1로 간다. 유한한 roadmap은 여전히
                        놓칠 수 있다 (sandbox에서 sample을 다시 뽑을 수 있다).</li>
                    <li><strong>유한한 <InlineMath math="n"/>에서는 최적이 아니다</strong>:
                        답은 <em>roadmap 안에서의</em> 최단 경로, 곧 무작위 점을 지나는
                        polyline이다. 여기 구현은 고정 반경 <InlineMath math="r"/> 안의 모든
                        쌍을 잇기 때문에, <InlineMath math="n"/>이 커지면 비용이 최적으로
                        수렴한다 (Karaman &amp; Frazzoli, 2011. 이 논문은 이 변형을 sPRM이라
                        부른다). 1996년의 원래 알고리즘은 이미 연결된 성분 안의 edge를
                        생략하므로 이 성질이 없다.</li>
                    <li><strong>Multi-query</strong>: sampling과 연결은 시작·목표와
                        무관하므로 roadmap 하나를 여러 query에 쓸 수 있다. RRT 계열은
                        single-query다.</li>
                    <li><strong>비용</strong>: 단순한 연결 방식은 거리 계산이{" "}
                        <InlineMath math="O(n^2)"/>이고, 가까운 쌍마다 collision checking이 붙는다.{" "}
                        <InlineMath math="r"/>이 고정이면 edge 수도{" "}
                        <InlineMath math="\Theta(n^2)"/>으로 는다. 다음 페이지의 PRM*는 반경을
                        줄여 edge를 줄인다. query 자체는 평범한 Dijkstra다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The single-query form used in this repository (start and goal join the
                    roadmap before connection, so one pass answers one query):
                </p>}
                ko={<p>
                    이 저장소는 single-query 형태를 쓴다. 시작·목표를 연결 전에 roadmap에
                    넣으므로 한 번 실행하면 query 하나에 답한다:
                </p>}
            />
            <Pseudocode code={`nodes ← [start, goal]
repeat until n free samples collected:                       # 1
    q ← uniform random state
    if q is collision-free:  append q to nodes
for each node v (in insertion order):                        # 2
    for each earlier node u with ‖u − v‖ ≤ r:                # 3
        if straight motion u → v is collision-free:
            add undirected edge (u, v) with weight ‖u − v‖
return dijkstra(nodes, edges, start, goal)                   # 4`}/>
            <T
                en={<ol>
                    <li>Rejection sampling: draw, test, keep. A cap on attempts prevents an
                        endless loop on a nearly full map.</li>
                    <li>Connecting each node only to <em>earlier</em> ones adds every
                        undirected edge once.</li>
                    <li>Every node uses the same fixed radius <InlineMath math="r"/>. PRM*
                        replaces this constant with a radius that shrinks with{" "}
                        <InlineMath math="n"/>.</li>
                    <li>The query is ordinary graph search, so any shortest-path algorithm
                        from the Graph Search section works.</li>
                </ol>}
                ko={<ol>
                    <li>rejection sampling이다. 상태를 뽑아 검사하고, 충돌이 없으면 남긴다.
                        시도 횟수에 상한을 두어, 거의 가득 찬 맵에서 무한 루프에 빠지지 않게
                        한다.</li>
                    <li>각 노드를 <em>앞선</em> 노드와만 이으면 무향 edge가 한 번씩만
                        들어간다.</li>
                    <li>모든 노드에 같은 고정 반경 <InlineMath math="r"/>을 쓴다. PRM*는 이
                        상수를 <InlineMath math="n"/>에 따라 줄어드는 반경으로 바꾼다.</li>
                    <li>query는 평범한 그래프 탐색이다. Graph Search 섹션의 어떤 최단 경로
                        알고리즘을 써도 된다.</li>
                </ol>}
            />
            <Proof title={t("Why more samples help (probabilistic completeness sketch)",
                "sample이 늘면 성공 확률이 1로 가는 이유 (probabilistic completeness 스케치)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> A feasible path{" "}
                            <InlineMath math="\sigma"/> exists with clearance{" "}
                            <InlineMath math="\delta > 0"/>. Cover it with{" "}
                            <InlineMath math="k"/> balls of radius{" "}
                            <InlineMath math="\delta/2"/> spaced so that any choice of one
                            sample per ball yields consecutive samples that are mutually
                            visible and within <InlineMath math="r"/>.
                        </p>
                        <BlockMath math="\Pr[\text{failure}] \;\le\; \sum_{i=1}^{k} \Pr[\text{ball } B_i \text{ empty}] \;=\; k\left(1 - \tfrac{\mu(B)}{\mu(C_{\text{free}})}\right)^{\!n} \;\xrightarrow[n \to \infty]{}\; 0"/>
                        <Terms items={[
                            ["\\sigma,\\ \\delta", "a feasible path and its clearance: the distance it keeps from obstacles"],
                            ["B_i,\\ k", <>the covering balls of radius <InlineMath math="\delta/2"/> along <InlineMath math="\sigma"/> and how many are needed</>],
                            ["\\mu(B)", "area of one ball, fixed and positive, which gives the exponential decay"],
                            ["n", "number of samples"],
                        ]}/>
                        <p>
                            One sample per ball suffices for a connected roadmap path, so
                            failure requires some ball to stay empty. That probability
                            vanishes exponentially. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> clearance <InlineMath math="\delta > 0"/>을
                            가진 실행 가능 경로 <InlineMath math="\sigma"/>가 존재한다. 이
                            경로를 반지름 <InlineMath math="\delta/2"/>짜리 공{" "}
                            <InlineMath math="k"/>개로 덮되, 공마다 sample 하나씩만 있으면
                            이웃 sample끼리 서로 보이고 <InlineMath math="r"/> 안에 들도록
                            간격을 잡는다.
                        </p>
                        <BlockMath math="\Pr[\text{실패}] \;\le\; \sum_{i=1}^{k} \Pr[B_i \text{ 비어 있음}] \;=\; k\left(1 - \tfrac{\mu(B)}{\mu(C_{\text{free}})}\right)^{\!n} \;\xrightarrow[n \to \infty]{}\; 0"/>
                        <Terms items={[
                            ["\\sigma,\\ \\delta", "실행 가능 경로와 그 clearance. 장애물과 유지하는 거리다"],
                            ["B_i,\\ k", <><InlineMath math="\sigma"/>를 덮는 반지름 <InlineMath math="\delta/2"/> 공들과 그 개수</>],
                            ["\\mu(B)", "공 하나의 넓이. 고정된 양수라서 지수 감쇠를 만든다"],
                            ["n", "sample 수"],
                        ]}/>
                        <p>
                            공마다 sample이 하나씩만 있으면 roadmap 경로가 이어지므로, 실패는
                            어떤 공이 비어 있어야만 가능하다. 그 확률은 지수적으로 사라진다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox puts a narrow doorway between start and goal. At 60 samples
                    the rooms almost never connect, and at 300 they almost always do. In
                    between, the resample button shows that the outcome depends on the draw.
                    The replay below is the repository demo on the benchmark maps. It shows the
                    three phases in order: dots, edges, then Dijkstra over the roadmap.
                </p>}
                ko={<p>
                    sandbox는 시작과 목표 사이에 좁은 문이 있는 맵이다. sample이 60개면 두 방이
                    거의 이어지지 않고, 300개면 거의 항상 이어진다. 그 사이에서는 뽑힌 sample에
                    따라 결과가 갈린다. 다시 뽑기 버튼으로 확인할 수 있다. 아래 replay는 벤치마크
                    맵에서 돌린 저장소 demo다. 점, edge, roadmap 위의 Dijkstra 순서로 세 단계가
                    나타난다.
                </p>}
            />
            <PrmSandbox/>
            <TraceReplay algo="prm" maps={["open01", "maze01"]} label={t(
                "Traces from the repository's PRM demo. Samples are drawn, the roadmap is connected, then Dijkstra answers the query over it",
                "저장소 PRM demo의 trace. sample을 뽑고, roadmap을 연결하고, 그 위에서 Dijkstra가 query에 답한다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The roadmap container, connection step, and Dijkstra query are shared with
                    PRM*. PRM itself is the sampling loop plus a connection pass with a fixed
                    radius. The full source follows.
                </p>}
                ko={<p>
                    roadmap 컨테이너, 연결 단계, Dijkstra query는 PRM*와 공유하는 모듈에 있다.
                    PRM 자체는 sampling 루프와 고정 반경 연결로 이루어진다. 전체 코드는 아래에
                    있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [
                            {
                                name: "python/navigation/global_planning/sampling/prm.py",
                                code: prmPy,
                                href: `${REPO}/python/navigation/global_planning/sampling/prm.py`,
                            },
                            {
                                name: "python/navigation/global_planning/sampling/_roadmap.py",
                                code: roadmapPy,
                                href: `${REPO}/python/navigation/global_planning/sampling/_roadmap.py`,
                            },
                        ],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/prm.cpp",
                            code: prmCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/prm.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete PRM implementation, embedded from the repository sources",
                    "PRM 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    L. E. Kavraki, P. Švestka, J.-C. Latombe, M. H. Overmars,{" "}
                    <a href="https://doi.org/10.1109/70.508439" target="_blank"
                       rel="noopener noreferrer">
                        <em>Probabilistic Roadmaps for Path Planning in High-Dimensional
                            Configuration Spaces</em>
                    </a>,
                    IEEE Transactions on Robotics and Automation, 1996.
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

export default Prm
