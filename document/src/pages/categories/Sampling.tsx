import {T, useTr} from "../../libs/i18n";
import Terms from "../../components/math/Terms";
import {BlockMath, InlineMath} from "../../components/math/Tex";
import SampleTreeVsRoadmapLive from "../../components/panels/intro/SampleTreeVsRoadmapLive";

const Sampling = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    Sampling-based planning does not try to cover the whole space. It draws random states,
                    keeps the ones that are collision-free, and connects them until the start and the goal
                    are in the same connected structure. This page defines the planning problem, the operations
                    the planners share, and the two guarantees that the algorithm pages prove.
                </p>}
                ko={<p>
                    Sampling 기반 planning은 공간 전체를 덮으려 하지 않는다. 무작위 상태를 뽑아 충돌이 없는
                    것만 남기고, 시작과 목표가 같은 연결 구조에 들어올 때까지 이어 붙인다. 이 페이지는 planning 문제,
                    planner들이 공유하는 연산, 그리고 각 알고리즘 페이지에서 증명하는 두 가지 보장을 정의한다.
                </p>}
            />

            <h2>{t("Why Sample", "왜 sampling인가")}</h2>
            <T
                en={<p>
                    Grids do not scale with dimension. A 2D grid at a sensible resolution has thousands of
                    cells, but at 100 steps per joint a 7-DOF arm needs <InlineMath math="10^{14}"/>.
                    Building the grid also means collision-checking every cell, and the search never
                    touches most of them. Sampling does not enumerate the space. It only collision-checks
                    the states it draws and the short motions between them, so the cost depends on how many
                    samples the problem needs rather than on the number of cells. What is given up is
                    certainty:
                    a finite set of samples cannot show that no path exists.
                </p>}
                ko={<p>
                    grid는 차원이 늘면 감당하기 어렵다. 적당한 해상도의 2D grid는 수천 셀이지만, 7-DOF 팔은
                    관절마다 100칸만 나눠도 <InlineMath math="10^{14}"/>개가 된다. grid를 만들려면 모든 셀의
                    충돌을 검사해야 하는데, 그 대부분은 탐색이 쓰지 않는다. sampling은 공간을 열거하지 않는다.
                    뽑은 상태와 그 사이의 짧은 이동만 collision checking한다. 그래서 비용은 셀 수가 아니라 문제를 푸는 데
                    필요한 sample 수에 따라 정해진다. 그 대신 확실성을 잃는다. 유한한 sample로는 경로가 없다는 사실을
                    보일 수 없다.
                </p>}
            />

            <h2>{t("Configuration Space and Clearance", "Configuration space와 clearance")}</h2>
            <T
                en={<>
                    <p>
                        A <strong>configuration</strong> <InlineMath math="q"/> is a list of numbers that
                        fixes the position of every point of the robot. The set of all configurations is
                        the <strong>configuration space</strong> <InlineMath math="\mathcal C"/>, and its
                        dimension <InlineMath math="d"/> is the number of degrees of freedom (Lozano-Pérez,
                        1983). In this space the robot is a single point, whatever its shape. The obstacle
                        region and the free space are
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>configuration</strong> <InlineMath math="q"/>는 로봇의 모든 점의 위치를 정하는 수의 목록이다. 모든
                        configuration의 집합이 <strong>configuration
                        space</strong> <InlineMath math="\mathcal C"/>이고, 그 차원 <InlineMath math="d"/>는 자유도의
                        수다(Lozano-Pérez, 1983). 이 공간에서 로봇은 모양과 관계없이 점 하나다. 장애물 영역과 free space는 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="\mathcal C_{\text{obs}} = \{\, q \in \mathcal C : A(q) \cap O \neq \emptyset \,\}, \qquad \mathcal C_{\text{free}} = \mathcal C \setminus \mathcal C_{\text{obs}}"/>
            <Terms items={[
                ["q,\\ \\mathcal C", t("a configuration and the set of all configurations", "configuration 하나와 모든 configuration의 집합")],
                ["A(q)", t("the set of workspace points the robot occupies at configuration q", "configuration q에서 로봇이 차지하는 workspace 점의 집합")],
                ["O", t("the obstacles in the workspace, a closed set", "workspace의 장애물. 닫힌 집합이다")],
                ["\\mathcal C_{\\text{obs}},\\ \\mathcal C_{\\text{free}}", t("the configurations in collision and the remaining ones", "충돌하는 configuration과 나머지 configuration")],
            ]}/>
            <T
                en={<p>
                    For a disc of radius <InlineMath math="\rho"/> that only
                    translates, <InlineMath math="q"/> is its centre
                    and <InlineMath math="q \in \mathcal C_{\text{obs}}"/> exactly when the centre is
                    within <InlineMath math="\rho"/> of an obstacle. A disc of radius 0.25 m in front of a
                    1.0 m doorway therefore becomes a point in front of a doorway of
                    width <InlineMath math="1.0 - 2(0.25) = 0.5"/> m. The point-robot planners in this
                    repository expect a map that has already been inflated in this way. Only SST checks the
                    disc itself.
                </p>}
                ko={<p>
                    평행 이동만 하는 반지름 <InlineMath math="\rho"/>의 disc라면 <InlineMath math="q"/>는 중심이고, 중심이
                    장애물에서 <InlineMath math="\rho"/> 이내일
                    때 <InlineMath math="q \in \mathcal C_{\text{obs}}"/>다. 그래서 폭 1.0 m인 문 앞에 있는 반지름 0.25 m의
                    disc는, 폭이 <InlineMath math="1.0 - 2(0.25) = 0.5"/> m인 문 앞에 있는 점과 같다. 이 저장소의 point robot
                    planner는 이렇게 이미 부풀린 맵을 받는다고 가정한다. disc 자체를 검사하는 것은 SST뿐이다.
                </p>}
            />
            <T
                en={<p>
                    <strong>The
                    problem.</strong> Given <InlineMath math="q_s, q_g \in \mathcal C_{\text{free}}"/>, find
                    a continuous
                    path <InlineMath math="\sigma"/> in <InlineMath math="\mathcal C_{\text{free}}"/> that
                    joins them. The optimal version asks for the path with the smallest cost, which on these
                    pages is length unless stated otherwise. The analysis of random samples needs one more
                    quantity, the distance the path keeps from the obstacles:
                </p>}
                ko={<p>
                    <strong>문제.</strong> <InlineMath math="q_s, q_g \in \mathcal C_{\text{free}}"/>가 주어질 때
                    둘을 잇는 연속
                    경로 <InlineMath math="\sigma"/>를 <InlineMath math="\mathcal C_{\text{free}}"/> 안에서 찾는다.
                    최적 문제에서는 비용이 가장 작은 경로를 찾으며, 따로 밝히지 않으면 비용은 길이다. 무작위 sample을 분석하려면 경로가 장애물과 유지하는 거리도
                    필요하다.
                </p>}
            />
            <BlockMath math="\operatorname{clr}(\sigma) = \min_{s \in [0,1]} \ \min_{q' \in \mathcal C_{\text{obs}}} \lVert \sigma(s) - q' \rVert"/>
            <Terms items={[
                ["\\sigma(s)", t("the path, with σ(0) = q_s and σ(1) = q_g", "경로. σ(0) = q_s, σ(1) = q_g")],
                ["\\operatorname{clr}(\\sigma)", t("clearance of the path: the smallest distance between a point of the path and an obstacle configuration", "경로의 clearance. 경로 위의 점과 장애물 configuration 사이의 최소 거리")],
                ["\\mathcal C_{\\text{obs}}", t("the configurations in collision", "충돌하는 configuration의 집합")],
            ]}/>
            <T
                en={<p>
                    A path
                    with <InlineMath math="\operatorname{clr}(\sigma) \ge \delta > 0"/> has <em>strong <InlineMath math="\delta"/>-clearance</em>,
                    and a problem that admits such a path for
                    some <InlineMath math="\delta > 0"/> is <em>robustly feasible</em> (Karaman &amp;
                    Frazzoli, 2011). The condition matters because a random point lands on a given curve
                    with probability zero. A path with clearance <InlineMath math="\delta"/> is surrounded
                    by a tube of positive volume whose points are all free, and samples do land there. If
                    two walls leave only a single line open between them, a path exists, but no
                    sampling-based planner finds it.
                </p>}
                ko={<p>
                    <InlineMath math="\operatorname{clr}(\sigma) \ge \delta > 0"/>인
                    경로는 <em>strong <InlineMath math="\delta"/>-clearance</em>를 가진다고 하고,
                    어떤 <InlineMath math="\delta > 0"/>에 대해 이런 경로가 있는 문제를 <em>robustly feasible</em>하다고
                    한다(Karaman &amp; Frazzoli, 2011). 이 조건이 필요한 까닭은 무작위 점이 주어진 곡선 위에 떨어질 확률이 0이기 때문이다.
                    clearance가 <InlineMath math="\delta"/>인 경로 주위에는 부피가 양수이고 모든 점이 free인 관 모양 영역이 있어서
                    sample이 그 안에 떨어질 수 있다. 두 벽 사이에 직선 하나만 열려 있다면 경로는 존재하지만 sampling 기반 planner는 그 경로를 찾지
                    못한다.
                </p>}
            />

            <h2>{t("The Building Blocks", "구성 요소")}</h2>
            <T
                en={<>
                    <p>
                        The planners in this category are built from five primitives:
                    </p>
                    <ul>
                        <li><code>sample()</code>: draw a random state.</li>
                        <li><code>is_state_valid(s)</code>: is this state collision-free?</li>
                        <li><code>is_motion_valid(a, b)</code>: is the straight motion between two
                            states collision-free?</li>
                        <li><code>distance(a, b)</code>: how far apart are two states?</li>
                        <li><code>steer(a, b, η)</code>: move from <InlineMath math="a"/> toward{" "}
                            <InlineMath math="b"/>, at most <InlineMath math="\eta"/> far.</li>
                    </ul>
                    <p>
                        The planner does not depend on the space behind these primitives. The same RRT* code
                        plans for a point robot in 2D and, in principle, for an arm in 7D.
                    </p>
                </>}
                ko={<>
                    <p>
                        이 카테고리의 planner는 다음 다섯 가지 primitive로 만든다:
                    </p>
                    <ul>
                        <li><code>sample()</code>: 무작위 상태를 뽑는다.</li>
                        <li><code>is_state_valid(s)</code>: 이 상태는 충돌이 없는가?</li>
                        <li><code>is_motion_valid(a, b)</code>: 두 상태 사이의 직선 이동은 충돌이
                            없는가?</li>
                        <li><code>distance(a, b)</code>: 두 상태는 얼마나 떨어져 있는가?</li>
                        <li><code>steer(a, b, η)</code>: <InlineMath math="a"/>에서{" "}
                            <InlineMath math="b"/> 쪽으로 최대 <InlineMath math="\eta"/>만큼
                            움직인다.</li>
                    </ul>
                    <p>
                        공간이 바뀌어도 planner 코드는 바뀌지 않는다. 같은 RRT* 코드로 2D 점 로봇의 경로를
                        계획할 수 있고, 원리적으로는 7D 팔의 경로도 계획할 수 있다.
                    </p>
                </>}
            />

            <h3>{t("Collision-checking resolution", "Collision checking의 해상도")}</h3>
            <T
                en={<p>
                    A segment contains infinitely many configurations,
                    so <code>is_motion_valid</code> usually tests a finite set of them at
                    spacing <InlineMath math="h"/>. The test can miss an obstacle.
                    With <InlineMath math="h = 0.2"/> m, checks at 0.4 m and 0.6 m along the segment pass on
                    both sides of a wall that occupies 0.45 m to 0.55 m. Any obstacle that covers less
                    than <InlineMath math="h"/> of the segment can be missed in this way. Clearance
                    information closes the gap:
                </p>}
                ko={<p>
                    선분에는 configuration이 무한히 많으므로 <code>is_motion_valid</code>는 보통 간격 <InlineMath math="h"/>로
                    유한 개만 검사한다. 이 검사는 장애물을 놓칠 수 있다. <InlineMath math="h = 0.2"/> m이면, 선분 위 0.45 m와 0.55 m
                    사이에 있는 벽은 0.4 m와 0.6 m 지점의 검사를 모두 통과한다. 선분을 <InlineMath math="h"/>보다 짧게 가리는 장애물은 모두 이렇게
                    놓칠 수 있다. clearance를 알면 이 문제를 없앨 수 있다.
                </p>}
            />
            <BlockMath math={t(
                "\\operatorname{clr}(q_i) > \\frac{h}{2} \\ \\text{ for every checked } q_i \\quad\\Longrightarrow\\quad \\text{the whole segment lies in } \\mathcal C_{\\text{free}}",
                "\\text{검사한 모든 } q_i \\text{에서 } \\operatorname{clr}(q_i) > \\frac{h}{2} \\quad\\Longrightarrow\\quad \\text{선분 전체가 } \\mathcal C_{\\text{free}} \\text{ 안에 있다}",
            )}/>
            <Terms items={[
                ["q_i", t("the checked configurations on the segment, including both ends", "선분 위에서 검사한 configuration. 양 끝점을 포함한다")],
                ["h", t("distance between consecutive checked configurations", "이웃한 검사 지점 사이의 거리")],
                ["\\operatorname{clr}(q_i)", t("distance between the checked configuration and the nearest configuration in collision", "검사 지점에서 가장 가까운 충돌 configuration까지의 거리")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Proof.</strong> Every point <InlineMath math="q"/> of the segment is
                        within <InlineMath math="h/2"/> of some <InlineMath math="q_i"/>.
                        If <InlineMath math="q"/> were in <InlineMath math="\mathcal C_{\text{obs}}"/>,
                        then <InlineMath math="\operatorname{clr}(q_i) \le \lVert q - q_i \rVert \le h/2"/>,
                        which contradicts the condition. In the example above both checks have a clearance
                        of 0.05 m, below <InlineMath math="h/2 = 0.1"/> m, so the condition fails and the
                        segment has to be checked more finely.
                    </p>
                    <p>
                        The occupancy grid in this repository avoids the choice of <InlineMath math="h"/>.
                        It visits every cell that the segment crosses, and when the segment passes exactly
                        through a cell corner it also requires the two adjacent cells to be free. The answer
                        is exact for a point robot on that grid. For an arm, a step in joint space moves the
                        tip by an amount that depends on the link lengths. A two-link arm with 1 m links
                        moves its tip by at most <InlineMath math="2|\Delta q_1| + |\Delta q_2|"/> metres,
                        so a step of 0.05 rad in both joints can move it 0.15 m.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>증명.</strong> 선분 위의 모든 점 <InlineMath math="q"/>는
                        어떤 <InlineMath math="q_i"/>에서 <InlineMath math="h/2"/> 이내에
                        있다. <InlineMath math="q"/>가 <InlineMath math="\mathcal C_{\text{obs}}"/>에
                        있다면 <InlineMath math="\operatorname{clr}(q_i) \le \lVert q - q_i \rVert \le h/2"/>가
                        되어 조건에 모순이다. 위 예에서 두 검사 지점의 clearance는 0.05 m로 <InlineMath math="h/2 = 0.1"/> m보다
                        작다. 조건이 성립하지 않으므로 이 선분은 더 촘촘히 검사해야 한다.
                    </p>
                    <p>
                        이 저장소의 occupancy grid는 <InlineMath math="h"/>를 고르지 않는다. 선분이 지나는 모든 셀을 방문하고, 선분이 셀
                        모서리를 정확히 지나면 이웃한 두 셀도 free여야 통과시킨다. 그 grid 위의 point robot에 대해서는 정확한 답이다. 로봇 팔에서는 관절
                        공간의 한 걸음이 끝점을 얼마나 움직이는지가 링크 길이에 달려 있다. 링크가 1 m인 2링크 팔의 끝점은
                        최대 <InlineMath math="2|\Delta q_1| + |\Delta q_2|"/> m 움직이므로, 두 관절을 0.05 rad씩 움직이면
                        끝점은 0.15 m까지 움직일 수 있다.
                    </p>
                </>}
            />
            <h3>{t("Cost of nearest-neighbour queries", "Nearest-neighbour query의 비용")}</h3>
            <T
                en={<p>
                    Every tree planner asks for the node nearest to a sample. A linear scan
                    over <InlineMath math="k"/> nodes costs <InlineMath math="k"/> distance evaluations, so
                    building a tree of <InlineMath math="n"/> nodes
                    costs <InlineMath math="1 + 2 + \dots + (n-1) = n(n-1)/2"/>.
                    For <InlineMath math="n = 5000"/> this is 12,497,500 evaluations. A kd-tree answers a
                    query in a number of steps that grows like <InlineMath math="\log n"/> at fixed
                    dimension (<InlineMath math="\log_2 5000 \approx 12.3"/>), with a constant that
                    increases quickly with <InlineMath math="d"/>. Angles need special treatment, because
                    359° and 1° are neighbours and a kd-tree built for Euclidean space does not know it
                    (Yershova &amp; LaValle, 2007). The implementations here use the linear scan, which is
                    easy to read and fast enough at a few thousand nodes.
                </p>}
                ko={<p>
                    tree planner는 매번 sample에 가장 가까운 노드를 찾는다. 노드 <InlineMath math="k"/>개를 차례로 훑으면
                    거리를 <InlineMath math="k"/>번 계산하므로, 노드 <InlineMath math="n"/>개짜리 tree를 만드는
                    데 <InlineMath math="1 + 2 + \dots + (n-1) = n(n-1)/2"/>번이
                    든다. <InlineMath math="n = 5000"/>이면 12,497,500번이다. kd-tree는 차원이 고정일
                    때 <InlineMath math="\log n"/>에 비례하는 단계로 query에
                    답하지만(<InlineMath math="\log_2 5000 \approx 12.3"/>), 그 상수는 <InlineMath math="d"/>에 따라
                    빠르게 커진다. 각도는 따로 다루어야 한다. 359°와 1°는 이웃인데 유클리드 공간용 kd-tree는 이를 알지 못하기 때문이다(Yershova &amp;
                    LaValle, 2007). 이 저장소의 구현은 선형 탐색을 쓴다. 읽기 쉽고 노드 수천 개에서는 충분히 빠르다.
                </p>}
            />

            <h2>{t("Trees and Roadmaps", "Tree와 Roadmap")}</h2>
            <T
                en={<ul>
                    <li>
                        <strong>Trees (RRT family)</strong> grow from the start: sample, find the
                        nearest tree node, steer toward the sample, add the edge if valid. The tree
                        naturally spreads into unexplored space (the Voronoi bias). It suits single-query
                        planning and extends to systems with dynamics.
                    </li>
                    <li>
                        <strong>Roadmaps (PRM family)</strong> sample the whole space up front,
                        connect neighbors into a graph, then answer queries with graph search. The
                        construction cost is spread over many queries, which suits a robot that keeps
                        working in one environment.
                    </li>
                </ul>}
                ko={<ul>
                    <li>
                        <strong>Tree (RRT 계열)</strong>는 시작점에서 자란다. sample을 뽑고, 가장
                        가까운 트리 노드를 찾고, sample 쪽으로 steer하고, 유효하면 edge를 더한다.
                        트리는 자연스럽게 아직 탐색하지 않은 공간으로 퍼진다(Voronoi bias). 단일 query에 적합하고,
                        dynamics가 있는 시스템으로도 확장된다.
                    </li>
                    <li>
                        <strong>Roadmap (PRM 계열)</strong>은 공간 전체를 미리 sampling해 이웃을
                        그래프로 잇고, query는 graph search로 답한다. 구축 비용을 여러 query가 나눠 가지므로,
                        한 환경에서 계속 일하는 로봇에 적합하다.
                    </li>
                </ul>}
            />

            <SampleTreeVsRoadmapLive/>

            <h2>{t("Guarantees", "보장")}</h2>
            <T
                en={<>
                    <p>
                        The guarantees are weaker than those of graph search. They are statements about what
                        happens as the number of samples <InlineMath math="n"/> grows, and both assume a
                        robustly feasible problem. An algorithm is <strong>probabilistically
                        complete</strong> if the probability that it has found a path tends to 1. It
                        is <strong>asymptotically optimal</strong> if, in addition, the cost of its best
                        path tends to the optimum with probability one (Karaman &amp; Frazzoli, 2011):
                    </p>
                </>}
                ko={<>
                    <p>
                        보장은 graph search보다 약하다. sample 수 <InlineMath math="n"/>이 커질 때의 성질이고, 둘 다 문제가
                        robustly feasible하다고 가정한다. 경로를 찾았을 확률이 1로 가면 <strong>probabilistically
                        complete</strong>하다고 한다. 여기에 더해 찾은 경로 중 가장 좋은 것의 비용이 확률 1로 최적 비용에
                        수렴하면 <strong>asymptotically optimal</strong>하다고 한다(Karaman &amp; Frazzoli, 2011).
                    </p>
                </>}
            />
            <BlockMath math="\lim_{n \to \infty} \Pr[\,Y_n < \infty\,] = 1, \qquad\qquad \Pr\!\left[\,\limsup_{n \to \infty} Y_n = c^*\right] = 1"/>
            <Terms items={[
                ["n", t("number of samples", "sample 수")],
                ["Y_n", t("cost of the best path the algorithm holds after n samples, infinite while it has none", "sample n개 뒤에 알고리즘이 가진 가장 좋은 경로의 비용. 경로가 없으면 무한대다")],
                ["c^*", t("cost of an optimal path", "최적 경로의 비용")],
            ]}/>
            <T
                en={<p>
                    Neither definition says how many samples are needed. That number depends on the volume
                    that has to be hit. If success requires a sample in a region <InlineMath math="V"/>,
                    each uniform sample lands there with
                    probability <InlineMath math="p = \mu(V)/\mu(\mathcal C_{\text{free}})"/>,
                    where <InlineMath math="\mu"/> is volume, and all <InlineMath math="n"/> miss it with
                    probability
                </p>}
                ko={<p>
                    두 정의 모두 sample이 몇 개 필요한지는 말하지 않는다. 그 수는 맞혀야 하는 영역의 부피에 달려 있다. 성공하려면
                    영역 <InlineMath math="V"/>에 sample이 있어야 한다고 하자. 균일 sample 하나가 그 안에 떨어질
                    확률은 <InlineMath math="p = \mu(V)/\mu(\mathcal C_{\text{free}})"/>이고(<InlineMath math="\mu"/>는
                    부피), <InlineMath math="n"/>개가 모두 빗나갈 확률은 다음과 같다.
                </p>}
            />
            <BlockMath math="(1-p)^n \le e^{-pn} \le \varepsilon \qquad \text{if} \qquad n \ge \frac{\ln(1/\varepsilon)}{p}"/>
            <Terms items={[
                ["p", t("probability that one sample lands in V", "sample 하나가 V에 떨어질 확률")],
                ["n", t("number of independent samples", "독립인 sample 수")],
                ["\\varepsilon", t("the accepted probability of missing V", "V를 놓칠 확률의 허용치")],
            ]}/>
            <T
                en={<p>
                    For a disc of radius 0.5 m in a free area of 100 m² we
                    get <InlineMath math="p = 0.25\pi/100 = 0.00785"/>, and 99% confidence
                    needs <InlineMath math="\ln(100)/p \approx 587"/> samples (584 from the exact
                    expression). Halving the radius
                    divides <InlineMath math="p"/> by <InlineMath math="2^d"/>, so the same confidence needs
                    4 times as many samples in the plane and 64 times as many in six dimensions. Narrow
                    passages are the common failure case of the whole family for this reason, and since the
                    planner cannot distinguish “not yet” from “never”, every implementation needs a limit on
                    samples or time.
                </p>}
                ko={<p>
                    넓이 100 m²의 free 영역에서 반지름 0.5 m인 원을 맞혀야
                    한다면 <InlineMath math="p = 0.25\pi/100 = 0.00785"/>이고, 99% 확률로 맞히려면
                    sample이 <InlineMath math="\ln(100)/p \approx 587"/>개 필요하다(정확한 식으로는 584개). 반지름을 절반으로
                    줄이면 <InlineMath math="p"/>는 <InlineMath math="2^d"/>로 나뉜다. 같은 확률을 얻으려면 평면에서는 4배, 6차원에서는
                    64배의 sample이 필요하다. 좁은 통로가 이 계열 전체의 대표적인 실패 사례인 이유다. planner는 아직 못 찾은 것인지 경로가 없는 것인지 구별할
                    수 없으므로, 모든 구현에는 sample 수나 시간의 상한이 필요하다.
                </p>}
            />
            <table>
                <thead>
                <tr>
                    <th>{t("Algorithm", "알고리즘")}</th>
                    <th>{t("Probabilistically complete", "Probabilistically complete")}</th>
                    <th>{t("Asymptotically optimal", "Asymptotically optimal")}</th>
                </tr>
                </thead>
                <tbody>
                <tr><td>PRM</td><td>{t("yes", "예")}</td><td>{t("yes with a fixed radius and every pair tried (sPRM), no for the 1996 version", "고정 반경 안의 모든 쌍을 이으면(sPRM) 예, 1996년 버전은 아니오")}</td></tr>
                <tr><td>PRM*, RRT*</td><td>{t("yes", "예")}</td><td>{t("yes, if the radius constant is large enough", "반경 상수가 충분히 크면 예")}</td></tr>
                <tr><td>RRT</td><td>{t("yes", "예")}</td><td>{t("no", "아니오")}</td></tr>
                <tr><td>RRT-Connect</td><td>{t("yes", "예")}</td><td>{t("not claimed", "주장하지 않음")}</td></tr>
                <tr><td>FMT*</td><td>{t("yes", "예")}</td><td>{t("yes, in the sense of convergence in probability", "확률 수렴의 의미에서 예")}</td></tr>
                <tr><td>SST</td><td>{t("for problems with enough clearance", "clearance가 충분한 문제에서만")}</td><td>{t("near-optimal, and optimal in the SST* version", "near-optimal, SST* 버전은 최적")}</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    Informed RRT* inherits the guarantee of RRT* and concentrates samples where an
                    improvement is possible. BIT* and its successors do the same with batches. Fast-RRT
                    changes the sampling distribution, and its page discusses what remains of the guarantee.
                </p>}
                ko={<p>
                    Informed RRT*는 RRT*의 보장을 유지하면서 개선이 가능한 영역에 sample을 집중한다. BIT*와 후속 알고리즘은 batch 단위로 같은 일을
                    한다. Fast-RRT는 sampling 분포를 바꾸므로, 보장이 어디까지 남는지를 해당 페이지에서 다룬다.
                </p>}
            />

            <h2>{t("Overview of the Algorithms", "알고리즘 분류")}</h2>
            <T
                en={<ul>
                    <li><strong>Feasibility first</strong>: RRT (grow a tree), RRT-Connect (grow
                        two, from both ends), PRM (build a roadmap).</li>
                    <li><strong>Optimality</strong>: RRT* and PRM* (rewire / connect at the radius
                        that preserves asymptotic optimality), plus accelerations like Fast-RRT
                        that keep the rewire and speed up the search.</li>
                    <li><strong>Informed &amp; batch</strong>: Informed RRT* (sample the ellipsoid
                        that can improve the solution), FMT* (marching over a batch), BIT*, ABIT*,
                        AIT*, EIT*, FCIT* (batches + heuristically ordered edge processing).</li>
                    <li><strong>Kinodynamic</strong>: SST, Kinodynamic RRT*, LQR-RRT* (plan
                        directly over dynamics, where steering exactly is hard or impossible).</li>
                </ul>}
                ko={<ul>
                    <li><strong>Feasibility 우선</strong>: RRT(트리 하나), RRT-Connect(양끝에서
                        둘), PRM(roadmap 구축).</li>
                    <li><strong>최적성</strong>: RRT*와 PRM*(asymptotic optimality가 보존되는 반경으로
                        rewire/연결), 그리고 rewire를 유지한 채 탐색을 가속하는 Fast-RRT.</li>
                    <li><strong>Informed &amp; batch</strong>: Informed RRT*(해를 개선할 수 있는
                        타원체만 sampling), FMT*(batch 단위 전파), BIT*, ABIT*, AIT*, EIT*,
                        FCIT*(batch와 heuristic 순서의 edge 처리).</li>
                    <li><strong>Kinodynamic</strong>: SST, Kinodynamic RRT*, LQR-RRT*(정확한 steer가
                        어렵거나 불가능한 dynamics 위에서 직접 계획).</li>
                </ul>}
            />

            <h2>References</h2>
            <ol>
                <li>
                    T. Lozano-Pérez,{" "}
                    <a href="https://doi.org/10.1109/TC.1983.1676196" target="_blank" rel="noopener noreferrer">
                        <em>Spatial Planning: A Configuration Space Approach</em>
                    </a>,
                    IEEE Transactions on Computers C-32(2):108–120, 1983.
                </li>
                <li>
                    S. Karaman, E. Frazzoli,{" "}
                    <a href="https://doi.org/10.1177/0278364911406761" target="_blank" rel="noopener noreferrer">
                        <em>Sampling-based Algorithms for Optimal Motion Planning</em>
                    </a>,
                    The International Journal of Robotics Research, 2011.
                </li>
                <li>
                    A. Yershova, S. M. LaValle,{" "}
                    <a href="https://doi.org/10.1109/TRO.2006.886840" target="_blank" rel="noopener noreferrer">
                        <em>Improving Motion-Planning Algorithms by Efficient Nearest-Neighbor
                        Searching</em>
                    </a>,
                    IEEE Transactions on Robotics 23(1):151–157, 2007.
                </li>
            </ol>
        </>
    )
}

export default Sampling
