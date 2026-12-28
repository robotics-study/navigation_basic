import {T, useTr} from "../../../../libs/i18n";
import Proof from "../../../../components/Proof";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import PrmStarSandbox from "../../../../components/panels/global/prm_star/PrmStarSandbox";
import prmStarPy from "../../../../../../python/navigation/global_planning/sampling/prm_star.py?raw";
import prmStarCpp from "../../../../../../cpp/src/global_planning/sampling/prm_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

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
                        A node has on
                        average <InlineMath math="n \zeta_d r_n^d / \mu(C_{\text{free}})"/> neighbors,
                        where <InlineMath math="\zeta_d"/> is the volume of the unit ball.
                        Substituting <InlineMath math="r_n"/> cancels <InlineMath math="n"/> and
                        leaves <InlineMath math="(\zeta_d \gamma^d / \mu(C_{\text{free}})) \log n"/>. A much
                        smaller radius breaks the graph into disconnected pieces. A much larger one adds
                        edges that convergence does not need. In the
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
                        노드 하나의 평균 이웃
                        수는 <InlineMath math="n \zeta_d r_n^d / \mu(C_{\text{free}})"/>다. <InlineMath math="\zeta_d"/>는
                        단위 공의 부피다. <InlineMath math="r_n"/>을 대입하면 <InlineMath math="n"/>이
                        소거되고 <InlineMath math="(\zeta_d \gamma^d / \mu(C_{\text{free}})) \log n"/>이 남는다. 반경이
                        훨씬 작으면 그래프가 여러 조각으로 끊기고, 훨씬 크면 수렴에 필요 없는 edge만 늘어난다. sandbox에서{" "}
                        <InlineMath math="n"/>을 100에서 800으로 올리면 반경은 6.4에서 2.7로
                        줄고, 경로 비용은 직선 하한 쪽으로 내려간다.
                    </p>
                </>}
            />
            <h3>{t("The constant γ", "상수 γ")}</h3>
            <T
                en={<p>
                    The scale alone is not enough. Karaman and Frazzoli (2011) prove almost sure convergence
                    of the cost to the optimum when
                </p>}
                ko={<p>
                    규모만으로는 충분하지 않다. Karaman과 Frazzoli(2011)는 다음 조건에서 비용이 확률 1로 최적에 수렴함을 증명했다.
                </p>}
            />
            <BlockMath math="\gamma \;>\; \gamma^*_{\text{PRM}} = 2\left(1 + \frac{1}{d}\right)^{1/d} \left(\frac{\mu(C_{\text{free}})}{\zeta_d}\right)^{1/d}"/>
            <Terms items={[
                ["\\gamma^*_{\\text{PRM}}", <T en={<><strong>new term</strong>: the threshold constant derived in the proof below</>} ko={<><strong>새로 추가된 항</strong>: 아래 증명에서 유도하는 threshold 상수</>}/>],
                ["d", t("dimension of the state space", "상태 공간의 차원")],
                ["\\mu(C_{\\text{free}})", t("volume of the free space", "free 공간의 부피")],
                ["\\zeta_d", t("volume of the unit ball in d dimensions, π for d = 2", "d차원 단위 공의 부피. d = 2이면 π")],
            ]}/>
            <T
                en={<p>
                    <strong>Example.</strong> For <InlineMath math="d = 2"/> and <InlineMath math="\mu(C_{\text{free}}) = 100"/> m², <InlineMath math="\gamma^* = 2\sqrt{1.5}\sqrt{100/\pi} = 13.82"/> m.
                    With <InlineMath math="n = 1500"/> we
                    have <InlineMath math="\sqrt{\ln 1500/1500} = 0.0698"/>, so the threshold radius is
                    0.965 m. At the threshold the average neighbor count
                    is <InlineMath math="2^d(1 + 1/d)\ln n"/>, which no longer depends on the volume of the
                    space:
                </p>}
                ko={<p>
                    <strong>예.</strong> <InlineMath math="d = 2"/>, <InlineMath math="\mu(C_{\text{free}}) = 100"/> m²이면 <InlineMath math="\gamma^* = 2\sqrt{1.5}\sqrt{100/\pi} = 13.82"/> m다. <InlineMath math="n = 1500"/>에서 <InlineMath math="\sqrt{\ln 1500/1500} = 0.0698"/>이므로
                    threshold 반경은 0.965 m다. threshold에서 평균 이웃 수는 <InlineMath math="2^d(1 + 1/d)\ln n"/>이고,
                    공간의 부피와 무관하다.
                </p>}
            />
            <table>
                <thead>
                <tr><th>{t("γ (d = 2, 100 m²)", "γ (d = 2, 100 m²)")}</th><th>{t("radius at n = 1500", "n = 1500에서의 반경")}</th><th>{t("mean neighbors", "평균 이웃 수")}</th><th>{t("radius at n = 5000", "n = 5000에서의 반경")}</th></tr>
                </thead>
                <tbody>
                <tr><td>{t("7.98 (FMT* constant)", "7.98 (FMT*의 상수)")}</td><td>0.557 m</td><td>2 ln n = 14.6</td><td>0.329 m</td></tr>
                <tr><td>13.82 (γ*)</td><td>0.965 m</td><td>6 ln n = 43.9</td><td>0.570 m</td></tr>
                <tr><td>{t("30 (repository default)", "30 (저장소 기본값)")}</td><td>2.095 m</td><td>206.8</td><td>1.238 m</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    The default lies well above the threshold on a 10 × 10 m map, which costs edges but
                    keeps the guarantee. In higher dimension the count at the threshold grows quickly:
                    at <InlineMath math="n = 1500"/> it is 43.9 for <InlineMath math="d=2"/>, 78
                    for <InlineMath math="d=3"/> and 546 for <InlineMath math="d=6"/>. Karaman and Frazzoli
                    also give a variant that connects each node to
                    its <InlineMath math="k = 2e\ln n"/> nearest neighbors, which is valid in every
                    dimension and does not need <InlineMath math="\mu(C_{\text{free}})"/>. The repository
                    implements only the radius version.
                </p>}
                ko={<p>
                    10 × 10 m 맵에서 기본값은 threshold보다 훨씬 크다. edge가 늘어나는 대신 보장은 유지된다. 차원이 높아지면 threshold에서의 이웃
                    수가 빠르게 늘어난다. <InlineMath math="n = 1500"/>일 때 <InlineMath math="d=2"/>에서
                    43.9, <InlineMath math="d=3"/>에서 78, <InlineMath math="d=6"/>에서 546이다. Karaman과
                    Frazzoli는 각 노드를 가장 가까운 <InlineMath math="k = 2e\ln n"/>개와 잇는 변형도 제시한다. 이 변형은 모든 차원에서
                    성립하고 <InlineMath math="\mu(C_{\text{free}})"/>를 몰라도 된다. 저장소는 반경 버전만 구현한다.
                </p>}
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
                        <InlineMath math="n"/> it can be better connected than PRM, because <InlineMath math="r_n"/> starts large
and shrinks only as samples get denser. How large it starts is set by <InlineMath math="\gamma"/>.</li>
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
                    <li>PRM처럼 <strong>probabilistically complete</strong>하다. 작은{" "}
                        <InlineMath math="n"/>에서는 PRM보다 잘 이어질 수 있다. <InlineMath math="r_n"/>이 크게 시작해 sample이
                        빽빽해질수록 줄어들기 때문이다. 얼마나 크게 시작하는지는 <InlineMath math="\gamma"/>가 정한다.</li>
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
            <Proof title={t("Where the scale and the constant come from", "반경의 규모와 상수의 유도")}>
                <T
                    en={<p>
                        <strong>Assumptions.</strong> The samples are independent and uniform
                        in <InlineMath math="C_{\text{free}}"/>. The optimal path can be approximated by
                        paths <InlineMath math="\sigma_n"/> whose length <InlineMath math="L_n"/> tends
                        to <InlineMath math="c^*"/> while their clearance shrinks no faster than the balls
                        below require. This holds in particular when the optimal path itself has positive
                        clearance. Fix <InlineMath math="\theta \in (0,1)"/> and
                        set <InlineMath math="q_n = r_n/(2+\theta)"/>.
                        Place <InlineMath math="M_n = \lceil L_n/(\theta q_n) \rceil"/> balls of
                        radius <InlineMath math="q_n"/> on <InlineMath math="\sigma_n"/> with
                        centers <InlineMath math="x_j"/> at most <InlineMath math="\theta q_n"/> apart, and
                        let <InlineMath math="n"/> be large enough that <InlineMath math="\sigma_n"/> has
                        clearance above <InlineMath math="(1+\theta)q_n"/>.
                    </p>}
                    ko={<p>
                        <strong>가정.</strong> sample은 <InlineMath math="C_{\text{free}}"/>에서 독립이고 균일하다. 최적
                        경로는 길이 <InlineMath math="L_n"/>이 <InlineMath math="c^*"/>로 가는
                        경로 <InlineMath math="\sigma_n"/>으로 근사할 수 있고, 그 clearance는 아래의 공이 요구하는 것보다 빨리 줄지 않는다.
                        최적 경로 자체의 clearance가 양수이면 이 조건은 성립한다. <InlineMath math="\theta \in (0,1)"/>을
                        고정하고 <InlineMath math="q_n = r_n/(2+\theta)"/>라 하자. <InlineMath math="\sigma_n"/> 위에
                        반지름 <InlineMath math="q_n"/>의
                        공 <InlineMath math="M_n = \lceil L_n/(\theta q_n) \rceil"/>개를 놓되, 이웃한
                        중심 <InlineMath math="x_j"/>의 간격을 <InlineMath math="\theta q_n"/> 이하로
                        한다. <InlineMath math="n"/>은 <InlineMath math="\sigma_n"/>의
                        clearance가 <InlineMath math="(1+\theta)q_n"/>보다 클 만큼 크다고 하자.
                    </p>}
                />
                <T
                    en={<p>
                        <strong>Step 1.</strong> Samples <InlineMath math="y_j, y_{j+1}"/> in consecutive
                        balls are at distance at most <InlineMath math="q_n + \theta q_n + q_n = r_n"/>, so
                        PRM* tries the pair. Both lie
                        within <InlineMath math="(1+\theta)q_n"/> of <InlineMath math="x_j"/>, inside a free
                        ball, so the edge is collision-free. If no ball is empty, start and goal are
                        connected.
                    </p>}
                    ko={<p>
                        <strong>1단계.</strong> 이웃한 공에 있는 sample <InlineMath math="y_j, y_{j+1}"/>의
                        거리는 <InlineMath math="q_n + \theta q_n + q_n = r_n"/> 이하이므로 PRM*는 이 쌍을 시도한다. 두
                        sample은 <InlineMath math="x_j"/>에서 <InlineMath math="(1+\theta)q_n"/> 이내, 곧 free인 공
                        안에 있으므로 edge에 충돌이 없다. 비어 있는 공이 없으면 시작과 목표가 이어진다.
                    </p>}
                />
                <T
                    en={<p><strong>Step 2.</strong> The probability that a given ball is empty is a power of <InlineMath math="n"/>:</p>}
                    ko={<p><strong>2단계.</strong> 정해진 공 하나가 비어 있을 확률은 <InlineMath math="n"/>의 거듭제곱이 된다.</p>}
                />
                <BlockMath math="\left(1 - \frac{\zeta_d q_n^d}{\mu(C_{\text{free}})}\right)^{\!n} \le \exp\!\left(-\frac{n\,\zeta_d q_n^d}{\mu(C_{\text{free}})}\right) = n^{-A}, \qquad A = \frac{\zeta_d}{\mu(C_{\text{free}})}\left(\frac{\gamma}{2+\theta}\right)^{\!d}"/>
                <Terms items={[
                    ["q_n", t("ball radius, r_n/(2+θ)", "공의 반지름. r_n/(2+θ)")],
                    ["A", t("the exponent. It appears because n q_n^d = (γ/(2+θ))^d log n", "지수. n q_n^d = (γ/(2+θ))^d log n이기 때문에 나타난다")],
                    ["\\zeta_d,\\ \\mu(C_{\\text{free}})", t("volume of the unit ball and of the free space", "단위 공과 free 공간의 부피")],
                    ["\\theta", t("overlap parameter of the balls", "공이 겹치는 정도를 정하는 parameter")],
                ]}/>
                <T
                    en={<p>
                        This is where the logarithm is needed.
                        With <InlineMath math="r_n \propto n^{-1/d}"/> the
                        exponent <InlineMath math="n q_n^d"/> stays bounded, and each ball remains empty
                        with a fixed positive probability.
                    </p>}
                    ko={<p>
                        logarithm이 필요한 이유가 여기에
                        있다. <InlineMath math="r_n \propto n^{-1/d}"/>이면 <InlineMath math="n q_n^d"/>가 유계여서
                        공마다 비어 있을 확률이 고정된 양수로 남는다.
                    </p>}
                />
                <T
                    en={<p><strong>Step 3.</strong> The number of balls grows as <InlineMath math="M_n = O(1/r_n) = O((n/\log n)^{1/d})"/>. The union bound gives</p>}
                    ko={<p><strong>3단계.</strong> 공의 수는 <InlineMath math="M_n = O(1/r_n) = O((n/\log n)^{1/d})"/>으로 늘어난다. union bound에서 다음을 얻는다.</p>}
                />
                <BlockMath math={t(
                    "\\Pr[\\text{some ball empty}] \\le M_n\\, n^{-A} = O\\!\\left((\\log n)^{-1/d}\\, n^{1/d - A}\\right)",
                    "\\Pr[\\text{빈 공이 있음}] \\le M_n\\, n^{-A} = O\\!\\left((\\log n)^{-1/d}\\, n^{1/d - A}\\right)",
                )}/>
                <Terms items={[
                    ["M_n", t("number of balls on the path", "경로 위에 놓인 공의 수")],
                    ["A", t("exponent from step 2", "2단계의 지수")],
                    ["d", t("dimension of the state space", "상태 공간의 차원")],
                ]}/>
                <T
                    en={<>
                        <p>
                            If <InlineMath math="A > 1 + 1/d"/>, the right side is summable
                            over <InlineMath math="n"/>, and by the Borel–Cantelli lemma empty balls occur
                            for only finitely many <InlineMath math="n"/> with probability one.
                            Some <InlineMath math="\theta > 0"/> satisfies this exactly
                            when <InlineMath math="(\zeta_d/\mu(C_{\text{free}}))(\gamma/2)^d > 1 + 1/d"/>,
                            and solving
                            for <InlineMath math="\gamma"/> gives <InlineMath math="\gamma^*_{\text{PRM}}"/>.
                        </p>
                        <p>
                            If only convergence in probability is required, the right side must merely tend
                            to zero, and <InlineMath math="A > 1/d"/> is enough. The same calculation then
                            gives the smaller
                            constant <InlineMath math="2(1/d)^{1/d}(\mu(C_{\text{free}})/\zeta_d)^{1/d}"/> of
                            Janson et al. (2015), who state it for FMT* and note that it also holds for
                            PRM*. The two constants differ because the two notions of convergence differ.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <InlineMath math="A > 1 + 1/d"/>이면 우변을 <InlineMath math="n"/>에 대해 더한 값이 유한하다.
                            Borel–Cantelli lemma에 따라 빈 공은 확률 1로 유한 개의 <InlineMath math="n"/>에서만 나타난다. 이를
                            만족하는 <InlineMath math="\theta > 0"/>이 존재할
                            조건은 <InlineMath math="(\zeta_d/\mu(C_{\text{free}}))(\gamma/2)^d > 1 + 1/d"/>이고, <InlineMath math="\gamma"/>에
                            대해 풀면 <InlineMath math="\gamma^*_{\text{PRM}}"/>이 된다.
                        </p>
                        <p>
                            확률 수렴만 요구하면 우변이 0으로 가기만 하면 되므로 <InlineMath math="A > 1/d"/>로 충분하다. 같은 계산에서 더 작은
                            상수 <InlineMath math="2(1/d)^{1/d}(\mu(C_{\text{free}})/\zeta_d)^{1/d}"/>가 나온다.
                            Janson et al.(2015)이 FMT*에 대해 제시한 값이며, PRM*에도 성립한다고 밝히고 있다. 두 상수가 다른 것은 요구하는 수렴의
                            종류가 다르기 때문이다.
                        </p>
                    </>}
                />
                <T
                    en={<p>
                        <strong>Step 4, the cost.</strong> Connectivity does not yet give optimality,
                        because zigzagging between balls can add length. Take
                        small <InlineMath math="\alpha, \beta \in (0,1)"/> and call
                        ball <InlineMath math="j"/> bad if no sample lies
                        within <InlineMath math="\beta q_n"/> of <InlineMath math="x_j"/>. By step 2 this
                        has probability at most <InlineMath math="n^{-\beta^d A} \to 0"/>, so the expected
                        number of bad balls is at most <InlineMath math="M_n n^{-\beta^d A}"/>, and Markov's
                        inequality bounds the probability of <InlineMath math="\alpha M_n"/> or more bad
                        balls by <InlineMath math="n^{-\beta^d A}/\alpha \to 0"/>. Otherwise, using a sample
                        within <InlineMath math="\beta q_n"/> in good balls and any sample in bad ones, the
                        length of the roadmap path <InlineMath math="Y_n"/> satisfies
                    </p>}
                    ko={<p>
                        <strong>4단계, 비용.</strong> 연결된다고 해서 바로 최적인 것은 아니다. 공 사이를 지그재그로 지나면 길이가 늘어난다.
                        작은 <InlineMath math="\alpha, \beta \in (0,1)"/>을
                        잡고, <InlineMath math="x_j"/>에서 <InlineMath math="\beta q_n"/> 이내에 sample이
                        없으면 <InlineMath math="j"/>번째 공을 나쁘다고 하자. 2단계에 따라 그
                        확률은 <InlineMath math="n^{-\beta^d A} \to 0"/> 이하이고, 나쁜 공의
                        기댓값은 <InlineMath math="M_n n^{-\beta^d A}"/> 이하다. Markov 부등식에 따라 나쁜
                        공이 <InlineMath math="\alpha M_n"/>개 이상일
                        확률은 <InlineMath math="n^{-\beta^d A}/\alpha \to 0"/> 이하다. 그렇지 않은 경우, 좋은
                        공에서는 <InlineMath math="\beta q_n"/> 이내의 sample을, 나쁜 공에서는 아무 sample이나 쓰면 roadmap 경로의
                        길이 <InlineMath math="Y_n"/>은 다음을 만족한다.
                    </p>}
                />
                <BlockMath math="\begin{aligned} Y_n &\le \sum_{j} \left(\theta q_n + \lVert y_j - x_j \rVert + \lVert y_{j+1} - x_{j+1} \rVert\right) \\ &\le M_n \theta q_n + 2(\alpha + \beta) M_n q_n \le (L_n + \theta q_n)\left(1 + \frac{2(\alpha+\beta)}{\theta}\right) \end{aligned}"/>
                <Terms items={[
                    ["Y_n", t("cost of the best roadmap path", "roadmap에서 가장 좋은 경로의 비용")],
                    ["\\theta q_n", t("spacing of the ball centers", "공 중심의 간격")],
                    ["\\alpha,\\ \\beta", t("allowed fraction of bad balls, and relative radius of the inner balls", "허용하는 나쁜 공의 비율과 안쪽 공의 상대 반지름")],
                    ["L_n", t("length of the approximating path, tending to c*", "근사 경로의 길이. c*로 수렴한다")],
                ]}/>
                <T
                    en={<p>
                        As <InlineMath math="n \to \infty"/> the right side tends
                        to <InlineMath math="c^*(1 + 2(\alpha+\beta)/\theta)"/>.
                        Since <InlineMath math="\alpha"/> and <InlineMath math="\beta"/> were arbitrary
                        and <InlineMath math="Y_n \ge c^*"/>, the cost converges
                        to <InlineMath math="c^*"/> in probability. Karaman and Frazzoli strengthen this
                        step to almost sure convergence. <InlineMath math="\blacksquare"/>
                    </p>}
                    ko={<p>
                        <InlineMath math="n \to \infty"/>이면
                        우변은 <InlineMath math="c^*(1 + 2(\alpha+\beta)/\theta)"/>로
                        간다. <InlineMath math="\alpha"/>와 <InlineMath math="\beta"/>는 임의로 작게 잡을 수
                        있고 <InlineMath math="Y_n \ge c^*"/>이므로 비용은 <InlineMath math="c^*"/>로 확률 수렴한다.
                        Karaman과 Frazzoli는 이 단계를 확률 1 수렴으로 강화한다. <InlineMath math="\blacksquare"/>
                    </p>}
                />
            </Proof>

            <h2>{t("Radii Below the Threshold", "Threshold보다 작은 반경")}</h2>
            <T
                en={<>
                    <p>
                        The proof gives a sufficient constant, not a necessary one. Random geometric graphs
                        have several scales, ordered by radius:
                    </p>
                    <ul>
                        <li><strong>Percolation</strong>, <InlineMath math="r = \Theta(n^{-1/d})"/>. Above a
                        critical constant the graph has one component containing a positive fraction of the
                        samples, but some samples stay isolated. Solovey and Kleinbort (2020) show for the
                        unit cube that below <InlineMath math="\gamma^* n^{-1/d}"/>,
                        with <InlineMath math="0.4 \le \gamma^* \le 0.6"/>, PRM fails with probability
                        tending to 1. Above it, PRM finds a path whose cost is within a constant factor of
                        the optimum, if start and goal are connected with a larger radius. The expected
                        number of neighbors is then a constant instead
                        of <InlineMath math="\Theta(\log n)"/>.</li>
                        <li><strong>Connectivity</strong>, <InlineMath math="\zeta_d r^d = \mu(C_{\text{free}}) \log n / n"/>.
                        Above this radius no sample is isolated. In the example with 100 m² and 1500 samples
                        it is 0.394 m, against 0.965 m for <InlineMath math="\gamma^*"/>.</li>
                        <li><strong>Asymptotic optimality</strong>,
                        at <InlineMath math="\gamma > \gamma^*_{\text{PRM}}"/>. Karaman and Frazzoli prove
                        that <InlineMath math="r = \gamma n^{-1/d}"/> is not asymptotically optimal for
                        any <InlineMath math="\gamma"/>, so a radius at the percolation scale gives a
                        constant-factor guarantee at best.</li>
                    </ul>
                    <p>
                        In practice <InlineMath math="\mu(C_{\text{free}})"/> is unknown, and the volume of
                        the whole space is a safe replacement because it can only
                        raise <InlineMath math="\gamma"/>. The guarantee is asymptotic. If a door is
                        narrower than the balls at the <InlineMath math="n"/> in use, the condition
                        “<InlineMath math="n"/> large enough” in the proof is not yet met, and PRM* can fail
                        exactly like PRM.
                    </p>
                </>}
                ko={<>
                    <p>
                        증명에서 얻은 상수는 충분조건이지 필요조건이 아니다. random geometric graph에는 여러 규모가 있고, 반경 순서로 적으면 다음과 같다.
                    </p>
                    <ul>
                        <li><strong>Percolation</strong>, <InlineMath math="r = \Theta(n^{-1/d})"/>. 임계 상수를
                        넘으면 sample의 일정 비율을 포함하는 성분 하나가 생기지만 고립된 sample도 남는다. Solovey와 Kleinbort(2020)는 단위
                        정육면체에서,
                        반경이 <InlineMath math="\gamma^* n^{-1/d}"/>(<InlineMath math="0.4 \le \gamma^* \le 0.6"/>)보다
                        작으면 PRM이 실패할 확률이 1로 간다는 것을 보였다. 그보다 크면, 시작과 목표를 더 큰 반경으로 연결한다는 조건에서 PRM이 찾는 경로의 비용은
                        최적의 상수 배 이내다. 이때 기대 이웃 수는 <InlineMath math="\Theta(\log n)"/>이 아니라 상수다.</li>
                        <li><strong>Connectivity</strong>, <InlineMath math="\zeta_d r^d = \mu(C_{\text{free}}) \log n / n"/>.
                        이 반경을 넘으면 고립된 sample이 없다. 100 m²에 sample 1500개인 예에서는 0.394
                        m이고, <InlineMath math="\gamma^*"/>의 반경은 0.965 m다.</li>
                        <li><strong>Asymptotic
                        optimality</strong>, <InlineMath math="\gamma > \gamma^*_{\text{PRM}}"/>. Karaman과
                        Frazzoli는 <InlineMath math="r = \gamma n^{-1/d}"/>이
                        어떤 <InlineMath math="\gamma"/>에서도 asymptotically optimal하지 않음을 증명했다. 따라서 percolation
                        규모의 반경으로는 상수 배 보장까지만 가능하다.</li>
                    </ul>
                    <p>
                        실제로는 <InlineMath math="\mu(C_{\text{free}})"/>를 모른다. 전체 공간의 부피를 대신
                        쓰면 <InlineMath math="\gamma"/>가 커지기만 하므로 안전하다. 이 보장은 점근적이다.
                        사용하는 <InlineMath math="n"/>에서 문이 공보다 좁으면 증명의 “<InlineMath math="n"/>이 충분히 크다”는 조건이
                        아직 성립하지 않고, PRM*도 PRM과 똑같이 실패할 수 있다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox runs PRM* and fixed-radius PRM on the <em>same samples</em>.
                    At 100 samples PRM's r = 2.5 roadmap is usually in pieces, while PRM*
                    connects thanks to its larger radius. At 800 both connect. The PRM* radius
                    has shrunk by then, and its cost is closer to the straight-line bound. Averaged over
                    seeds 1 to 20, the cost is 21.64 against 21.69 at 800 samples, where the bound is 21.21.
                    PRM* does not save edges at these sizes, because its radius stays above 2.5 until
                    about 1000 samples. It adds 16,823 edges at 800 samples and PRM adds 14,282. The
                    advantage in the order of growth appears only beyond that point. The
                    replay below is the repository demo on the benchmark maps.
                </p>}
                ko={<p>
                    sandbox는 <em>같은 sample</em> 위에서 PRM*와 고정 반경 PRM을 돌린다. sample이
                    100개면 r = 2.5인 PRM roadmap은 대개 끊겨 있고, 반경이 더 큰 PRM*는
                    이어진다. 800개로 올리면 둘 다 이어진다. 이때 PRM*의 반경은 줄어 있고 비용은
                    직선 하한에 더 가깝다. seed 1–20 평균 비용은 sample 800개에서 21.64와 21.69이고 하한은 21.21이다. 이 크기에서는 PRM*가
                    edge를 아끼지 못한다. sample이 약 1000개가 될 때까지 반경이 2.5보다 크기 때문이다. 800개일 때 edge는 PRM*가 16,823개,
                    PRM이 14,282개다. 증가 차수에서 오는 이점은 그 이후에야 나타난다. 아래 replay는 벤치마크 맵에서 돌린 저장소 demo다.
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
                <li>
                    L. Janson, E. Schmerling, A. Clark, M. Pavone,{" "}
                    <a href="https://doi.org/10.1177/0278364915577958" target="_blank" rel="noopener noreferrer">
                        <em>Fast Marching Tree: A Fast Marching Sampling-Based Method for Optimal Motion Planning in Many Dimensions</em>
                    </a>,
                    The International Journal of Robotics Research, 2015.
                </li>
                <li>
                    K. Solovey, M. Kleinbort,{" "}
                    <a href="https://doi.org/10.1177/0278364919859627" target="_blank" rel="noopener noreferrer">
                        <em>The Critical Radius in Sampling-based Motion Planning</em>
                    </a>,
                    The International Journal of Robotics Research 39(2–3):266–285, 2020.
                </li>
            </ol>
        </>
    )
}

export default PrmStar
