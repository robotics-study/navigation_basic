import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import PrmStarSandbox from "../../../../components/panels/global/prm_star/PrmStarSandbox";
import prmStarPy from "../../../../../../python/navigation/global_planning/sampling/prm_star.py?raw";
import prmStarCpp from "../../../../../../cpp/src/global_planning/sampling/prm_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const PrmStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    PRM's fixed radius is hard to choose. If it is too small, the roadmap
                    breaks into pieces. If it is large enough, every node collects a number of
                    edges proportional to <InlineMath math="n"/>, and the roadmap becomes
                    expensive. PRM* (Karaman &amp; Frazzoli, 2011) shrinks the connection
                    radius as the sample count grows, slowly enough that each node keeps{" "}
                    <InlineMath math="\Theta(\log n)"/> neighbors. The graph stays sparse, and
                    the path cost still converges to the <em>optimum</em> almost surely.
                </p>}
                ko={<p>
                    PRM의 고정 반경은 고르기 어렵다. 너무 작으면 roadmap이 여러 조각으로
                    끊긴다. 충분히 크게 잡으면 노드마다 <InlineMath math="n"/>에 비례하는 수의
                    edge가 붙어 roadmap이 비싸진다. PRM*(Karaman &amp; Frazzoli, 2011)는 sample
                    수가 늘수록 연결 반경을 줄인다. 이때 노드마다{" "}
                    <InlineMath math="\Theta(\log n)"/>개의 이웃이 남을 만큼 천천히 줄인다.
                    그러면 그래프는 sparse하게 유지되고, 경로 비용은 여전히 거의 확실히{" "}
                    <em>최적</em>으로 수렴한다.
                </p>}
            />

            <h2>{t("A Connection Radius That Shrinks with n", "n에 따라 줄어드는 반경")}</h2>
            <T
                en={<>
                    <p>
                        Random geometric graph theory gives the threshold scale. Connect every
                        pair of <InlineMath math="n"/> uniform samples within
                    </p>
                    <BlockMath math="r_n \;=\; \gamma \left(\frac{\log n}{n}\right)^{1/d}"/>
                    <Terms items={[
                        ["r_n", <><strong>new in PRM*</strong>: the connection radius, now a function of the sample count instead of a constant</>],
                        ["n", "number of roadmap nodes"],
                        ["d", <>dimension of the state space (here <InlineMath math="d = 2"/>, hence the square root)</>],
                        ["\\gamma", <>a constant that must exceed a space-dependent threshold <InlineMath math="\gamma^*"/> for the guarantees to hold</>],
                    ]}/>
                    <p>
                        Below this scale the graph breaks into disconnected pieces. Well above
                        it, extra edges add cost without being needed for convergence. At this
                        scale the expected neighbor count grows like{" "}
                        <InlineMath math="\log n"/>. That is enough for near-optimal routes to
                        appear in the graph, and few enough to keep the roadmap sparse. In the
                        sandbox the radius shrinks from 6.4 to 2.7 as{" "}
                        <InlineMath math="n"/> goes from 100 to 800, while the path cost moves
                        toward the straight-line bound.
                    </p>
                </>}
                ko={<>
                    <p>
                        random geometric graph 이론이 임계 규모를 알려 준다.{" "}
                        <InlineMath math="n"/>개의 균일 sample에서 다음 거리 안의 쌍을 모두
                        잇는다.
                    </p>
                    <BlockMath math="r_n \;=\; \gamma \left(\frac{\log n}{n}\right)^{1/d}"/>
                    <Terms items={[
                        ["r_n", <><strong>새로 추가된 항</strong>: 연결 반경. 상수가 아니라 sample 수의 함수다</>],
                        ["n", "roadmap 노드 수"],
                        ["d", <>상태 공간의 차원 (여기서는 <InlineMath math="d = 2"/>라서 제곱근)</>],
                        ["\\gamma", <>공간에 따른 threshold <InlineMath math="\gamma^*"/>보다 커야 보장이 성립하는 상수</>],
                    ]}/>
                    <p>
                        반경이 이 규모보다 작으면 그래프가 여러 조각으로 끊긴다. 훨씬 크면
                        수렴에 필요 없는 edge만 늘어난다. 이 규모에서는 기대 이웃 수가{" "}
                        <InlineMath math="\log n"/>처럼 자란다. suboptimal 경로가 그래프 안에
                        나타나기에 충분하면서 roadmap은 sparse하게 유지되는 수준이다. sandbox에서{" "}
                        <InlineMath math="n"/>을 100에서 800으로 올리면 반경은 6.4에서 2.7로
                        줄고, 경로 비용은 직선 하한 쪽으로 내려간다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Asymptotically optimal</strong>: with{" "}
                        <InlineMath math="\gamma"/> above the threshold, the returned cost
                        converges to the optimum almost surely as{" "}
                        <InlineMath math="n \to \infty"/>. PRM with a fixed radius converges
                        too, but needs many more edges.</li>
                    <li><strong>Probabilistically complete</strong>, like PRM. At small{" "}
                        <InlineMath math="n"/> it is often <em>better</em> connected in
                        practice, because <InlineMath math="r_n"/> starts large and shrinks
                        only as samples get denser.</li>
                    <li><strong>Still multi-query</strong>: sampling and connection do not
                        depend on the query.</li>
                    <li><strong>Cost</strong>: the expected number of edges is{" "}
                        <InlineMath math="\Theta(n \log n)"/>, against{" "}
                        <InlineMath math="\Theta(n^2)"/> for a fixed radius. This
                        repository's all-pairs connection does{" "}
                        <InlineMath math="O(n^2)"/> distance computations either way.</li>
                </ul>}
                ko={<ul>
                    <li><strong>asymptotically optimal</strong>: <InlineMath math="\gamma"/>가 threshold를
                        넘으면 <InlineMath math="n \to \infty"/>에서 반환 비용이 거의 확실히
                        최적으로 수렴한다. 고정 반경 PRM도 수렴하지만 edge가 훨씬 많이
                        필요하다.</li>
                    <li>PRM처럼 <strong>probabilistically complete</strong>다. 실제로는 작은{" "}
                        <InlineMath math="n"/>에서 <em>더 잘</em> 이어지는 경우가 많다.{" "}
                        <InlineMath math="r_n"/>이 크게 시작해 sample이 빽빽해질수록 줄기
                        때문이다.</li>
                    <li><strong>여전히 multi-query</strong>: sampling과 연결은 query와
                        무관하다.</li>
                    <li><strong>비용</strong>: 기대 edge 수가{" "}
                        <InlineMath math="\Theta(n \log n)"/>이다. 고정 반경에서는{" "}
                        <InlineMath math="\Theta(n^2)"/>이다. 이 저장소는 모든 쌍의 거리를
                        재므로 거리 계산은 어느 쪽이든 <InlineMath math="O(n^2)"/>이다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    One line changes relative to PRM. The radius is computed from the final
                    node count before the connection pass:
                </p>}
                ko={<p>
                    PRM에서 한 줄이 바뀐다. 연결 패스 전에 최종 노드 수로 반경을 계산한다:
                </p>}
            />
            <Pseudocode code={`nodes ← [start, goal] + n free samples          # same as PRM
r ← γ · (log |nodes| / |nodes|)^(1/d)           # 1  the PRM* radius
for each node v (in insertion order):
    for each earlier node u with ‖u − v‖ ≤ r:   # 2
        if straight motion u → v is collision-free:
            add undirected edge (u, v) with weight ‖u − v‖
return dijkstra(nodes, edges, start, goal)`}/>
            <T
                en={<ol>
                    <li>The radius is computed once, from the count that includes start and
                        goal. This works because the roadmap is built in one batch. An
                        incremental planner such as RRT* recomputes it at every
                        insertion.</li>
                    <li>Everything else (sampling, connection order, query) is the same as
                        in PRM.</li>
                </ol>}
                ko={<ol>
                    <li>시작·목표를 포함한 노드 수로 반경을 한 번만 계산한다. roadmap을 batch로
                        한 번에 만들기 때문에 가능하다. RRT*처럼 incremental한 planner는
                        노드를 넣을 때마다 다시 계산한다.</li>
                    <li>sampling, 연결 순서, query는 모두 PRM과 같다.</li>
                </ol>}
            />
            <Proof title={t("Why log n neighbors is the threshold", "이웃 log n개가 임계인 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Pack the free space with disjoint balls of
                            radius <InlineMath math="r_n/2"/>. There are roughly{" "}
                            <InlineMath math="\mu(C_{\text{free}})/\mu(B_{r_n/2})"/> of them.
                            The expected number of samples per ball is
                        </p>
                        <BlockMath math="n \cdot \frac{\mu(B_{r_n/2})}{\mu(C_{\text{free}})} \;=\; \Theta\!\left(n \cdot r_n^{\,d}\right) \;=\; \Theta\!\left(\gamma^d \log n\right)"/>
                        <Terms items={[
                            ["B_{r_n/2}", <>a ball of half the connection radius. Two samples in the same ball are always within <InlineMath math="r_n"/></>],
                            ["\\mu(\\cdot)", "area (volume) of a region"],
                            ["n \\cdot r_n^{\\,d}", <>plugging in <InlineMath math="r_n = \gamma(\log n / n)^{1/d}"/> makes the <InlineMath math="n"/> cancel, leaving <InlineMath math="\log n"/></>],
                        ]}/>
                        <p>
                            With <InlineMath math="\Theta(\log n)"/> expected samples per ball
                            and <InlineMath math="\gamma"/> large enough, the probability that{" "}
                            <em>some</em> ball among the <InlineMath math="\Theta(n/\log n)"/>{" "}
                            of them stays empty is summable (coupon-collector asymptotics). So
                            eventually every ball along any path is occupied. That gives
                            connectivity, and the slack in <InlineMath math="\gamma"/> leaves
                            enough nearby alternatives for near-optimal routes. If the radius
                            shrinks faster, say <InlineMath math="r_n \sim n^{-1/d}"/> without
                            the log, some balls stay empty however large{" "}
                            <InlineMath math="n"/> gets. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> free 공간을 반지름{" "}
                            <InlineMath math="r_n/2"/>짜리 서로소 공들로 채우면 대략{" "}
                            <InlineMath math="\mu(C_{\text{free}})/\mu(B_{r_n/2})"/>개가
                            들어간다. 공 하나당 기대 sample 수는
                        </p>
                        <BlockMath math="n \cdot \frac{\mu(B_{r_n/2})}{\mu(C_{\text{free}})} \;=\; \Theta\!\left(n \cdot r_n^{\,d}\right) \;=\; \Theta\!\left(\gamma^d \log n\right)"/>
                        <Terms items={[
                            ["B_{r_n/2}", <>반지름이 연결 반경의 절반인 공. 같은 공의 두 sample은 반드시 <InlineMath math="r_n"/> 안에 든다</>],
                            ["\\mu(\\cdot)", "영역의 넓이(부피)"],
                            ["n \\cdot r_n^{\\,d}", <><InlineMath math="r_n = \gamma(\log n / n)^{1/d}"/>를 대입하면 <InlineMath math="n"/>이 소거되고 <InlineMath math="\log n"/>만 남는다</>],
                        ]}/>
                        <p>
                            공마다 기대 sample이 <InlineMath math="\Theta(\log n)"/>개이고{" "}
                            <InlineMath math="\gamma"/>가 충분히 크면,{" "}
                            <InlineMath math="\Theta(n/\log n)"/>개의 공 중{" "}
                            <em>하나라도</em> 비어 있을 확률의 합이 유한하다 (coupon collector
                            점근). 따라서 언젠가는 어떤 경로를 따라가든 모든 공에 sample이 든다.
                            여기서 연결성이 나온다. <InlineMath math="\gamma"/>에 여유가 있으면
                            주변에 우회로도 충분히 생겨 suboptimal 경로가 만들어진다. 반경을 더 빨리
                            줄이면(예를 들어 log 없이 <InlineMath math="r_n \sim n^{-1/d}"/>){" "}
                            <InlineMath math="n"/>이 아무리 커져도 비어 있는 공이 남는다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox runs PRM* and fixed-radius PRM on the <em>same samples</em>.
                    At 100 samples PRM's r = 2.5 roadmap is usually in pieces, while PRM*
                    connects thanks to its larger radius. At 800 both connect. The PRM* radius
                    has shrunk by then, and its cost is closer to the straight-line bound. The
                    replay below is the repository demo on the benchmark maps.
                </p>}
                ko={<p>
                    sandbox는 <em>같은 sample</em> 위에서 PRM*와 고정 반경 PRM을 돌린다. sample이
                    100개면 r = 2.5인 PRM roadmap은 대개 끊겨 있고, 반경이 더 큰 PRM*는
                    이어진다. 800개로 올리면 둘 다 이어진다. 이때 PRM*의 반경은 줄어 있고 비용은
                    직선 하한에 더 가깝다. 아래 replay는 벤치마크 맵에서 돌린 저장소 demo다.
                </p>}
            />
            <PrmStarSandbox/>
            <TraceReplay algo="prm_star" maps={["open01", "maze01"]} label={t(
                "Traces from the repository's PRM* demo. The phases are the same as PRM, with the radius computed from the final sample count",
                "저장소 PRM* demo의 trace. PRM과 같은 세 단계이고, 반경만 최종 sample 수로 계산한다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The roadmap code is shared with PRM. PRM* is the sampling loop plus the
                    one-line radius formula. The full source follows.
                </p>}
                ko={<p>
                    roadmap 코드는 PRM과 공유한다. PRM*는 sampling 루프에 한 줄짜리 반경 공식을
                    더한 것이다. 전체 코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/prm_star.py",
                            code: prmStarPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/prm_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/prm_star.cpp",
                            code: prmStarCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/prm_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete PRM* implementation, embedded from the repository sources",
                    "PRM* 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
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
                    L. E. Kavraki, P. Švestka, J.-C. Latombe, M. H. Overmars,{" "}
                    <a href="https://doi.org/10.1109/70.508439" target="_blank"
                       rel="noopener noreferrer">
                        <em>Probabilistic Roadmaps for Path Planning in High-Dimensional
                            Configuration Spaces</em>
                    </a>,
                    IEEE Transactions on Robotics and Automation, 1996.
                </li>
            </ol>
        </>
    )
}

export default PrmStar
