import {T, useTr} from "../../../../libs/i18n";
import Proof from "../../../../components/Proof";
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

            <h2>{t("One Extension", "확장 한 번")}</h2>
            <T
                en={<p>
                    The problem is to join a start to a goal region, here a ball of
                    radius <InlineMath math="\delta_g"/> around the goal, by a path in the free space. RRT
                    keeps a tree <InlineMath math="T"/> whose root is the start and whose edges are all
                    collision-free. One iteration draws a sample <InlineMath math="x_{\text{rand}}"/>, finds
                    the nearest tree node <InlineMath math="x_{\text{near}}"/> and <em>steers</em> from it
                    toward the sample:
                </p>}
                ko={<p>
                    문제는 시작점과 goal 영역(여기서는 goal을 중심으로 하는 반지름 <InlineMath math="\delta_g"/>의 공)을 free 공간 안의
                    경로로 잇는 것이다. RRT는 뿌리가 시작점이고 모든 edge에 충돌이 없는 트리 <InlineMath math="T"/>를 유지한다. 한 번의 반복에서
                    sample <InlineMath math="x_{\text{rand}}"/>를 뽑고, 가장 가까운 트리
                    노드 <InlineMath math="x_{\text{near}}"/>를 찾고, 거기서 sample 쪽으로 <em>steer</em>한다.
                </p>}
            />
            <BlockMath math="x_{\text{near}} = \arg\min_{v \in T} \lVert x_{\text{rand}} - v \rVert, \qquad x_{\text{new}} = x_{\text{near}} + \min\!\left\{1,\ \frac{\eta}{\lVert x_{\text{rand}} - x_{\text{near}} \rVert}\right\}\left(x_{\text{rand}} - x_{\text{near}}\right)"/>
            <Terms items={[
                ["T", t("the current tree", "현재 트리")],
                ["x_{\\text{rand}}", t("the sample of this iteration", "이번 반복의 sample")],
                ["x_{\\text{near}}", t("tree node nearest to the sample", "sample에 가장 가까운 트리 노드")],
                ["x_{\\text{new}}", t("end of the extension. It joins the tree if the segment from x_near is free", "확장의 끝점. x_near에서 오는 선분에 충돌이 없으면 트리에 들어간다")],
                ["\\eta", <T en={<><strong>new term</strong>: the step size, the longest edge the tree can have</>} ko={<><strong>새로 추가된 항</strong>: step size. 트리 edge의 최대 길이다</>}/>],
            ]}/>
            <T
                en={<p>
                    <strong>Example.</strong> Let the tree have the
                    nodes <InlineMath math="(1,5), (2,5), (3,5)"/> and let <InlineMath math="\eta = 1"/>.
                    The sample <InlineMath math="(7,8)"/> has distances 6.71, 5.83 and 5 to them,
                    so <InlineMath math="x_{\text{near}} = (3,5)"/>. The factor
                    is <InlineMath math="\min\{1, 1/5\} = 0.2"/> and <InlineMath math="x_{\text{new}} = (3,5) + 0.2\,(4,3) = (3.8, 5.6)"/>.
                    The sample itself is discarded. If it had been at <InlineMath math="(3.3, 5.4)"/>, at
                    distance 0.5, the factor would be 1 and the tree would reach it exactly. Steering along
                    a straight line assumes that the robot can move that way. For systems with dynamics this
                    step is replaced by an integration of the motion, as on the SST page.
                </p>}
                ko={<p>
                    <strong>예.</strong> 트리에 노드 <InlineMath math="(1,5), (2,5), (3,5)"/>가
                    있고 <InlineMath math="\eta = 1"/>이라 하자. sample <InlineMath math="(7,8)"/>까지의 거리는 각각 6.71,
                    5.83, 5이므로 <InlineMath math="x_{\text{near}} = (3,5)"/>다.
                    계수는 <InlineMath math="\min\{1, 1/5\} = 0.2"/>이고 <InlineMath math="x_{\text{new}} = (3,5) + 0.2\,(4,3) = (3.8, 5.6)"/>이다.
                    sample 자체는 버린다. sample이 거리 0.5인 <InlineMath math="(3.3, 5.4)"/>였다면 계수가 1이 되어 트리가 sample에
                    정확히 닿는다. 직선으로 steer하려면 로봇이 그렇게 움직일 수 있어야 한다. dynamics가 있는 시스템에서는 SST 페이지에서처럼 이 단계를 운동의
                    적분으로 바꾼다.
                </p>}
            />

            <h2>{t("Voronoi Bias", "Voronoi bias")}</h2>
            <T
                en={<>
                    <p>
                        The nearest-node rule decides where the tree grows. A node is chosen when the sample
                        lands in its Voronoi cell, so for uniform samples
                    </p>
                    <BlockMath math="\Pr[\text{node } v \text{ is selected}] \;=\; \frac{\mu(\mathrm{Vor}(v))}{\mu(X)}"/>
                    <Terms items={[
                        ["v", "a node of the tree. The formula gives the probability of being selected. The extension itself can still fail on an obstacle"],
                        ["\\mathrm{Vor}(v)", <>the Voronoi cell of <InlineMath math="v"/>: the region of states closer to <InlineMath math="v"/> than to any other tree node</>],
                        ["\\mu(\\cdot)", "area (volume) of a region"],
                        ["X", "the sampling domain (the whole state space)"],
                    ]}/>
                    <p>
                        Take the three nodes of the example in a 10 × 10 map. The cell boundaries are the
                        lines <InlineMath math="x = 1.5"/> and <InlineMath math="x = 2.5"/>, so the cells
                        have areas 15, 10 and 75, and the nodes are selected with probability 0.15, 0.10 and
                        0.75. The node that faces the empty part of the map receives three quarters of the
                        extensions. A planner that picked a node at random would give it one third.
                    </p>
                    <p>
                        In general the cells of nodes on the convex hull of the tree extend to the edge of
                        the map, while the cells of interior nodes are bounded by their neighbors. While the
                        tree is small compared with the map, almost all of the area therefore belongs to
                        nodes on its boundary, and the tree grows <em>toward unexplored space</em>. This is
                        the "rapidly-exploring" in the name. As the tree fills the map, the cells become
                        similar in size and the extensions refine the interior instead.
                    </p>
                    <p>
                        The cells ignore obstacles. A node pressed against a wall can own a large cell
                        behind that wall, be selected again and again, and fail every time. The sandbox's
                        bug trap is built to show this case.
                    </p>
                </>}
                ko={<>
                    <p>
                        가장 가까운 노드를 고르는 규칙이 트리가 자라는 방향을 정한다. sample이 어떤 노드의 Voronoi 셀에 떨어지면 그 노드가 선택되므로, 균일
                        sample에서는 다음이 성립한다.
                    </p>
                    <BlockMath math="\Pr[\text{노드 } v \text{가 선택됨}] \;=\; \frac{\mu(\mathrm{Vor}(v))}{\mu(X)}"/>
                    <Terms items={[
                        ["v", "트리의 노드 하나. 식은 선택될 확률이다. 선택되어도 장애물 때문에 확장이 실패할 수 있다"],
                        ["\\mathrm{Vor}(v)", <><InlineMath math="v"/>의 Voronoi 셀. 다른 어떤 트리 노드보다 <InlineMath math="v"/>에 가까운 상태들의 영역</>],
                        ["\\mu(\\cdot)", "영역의 넓이(부피)"],
                        ["X", "sample을 뽑는 정의역 (상태 공간 전체)"],
                    ]}/>
                    <p>
                        위 예의 세 노드가 10 × 10 맵에 있다고 하자. 셀의 경계는
                        직선 <InlineMath math="x = 1.5"/>와 <InlineMath math="x = 2.5"/>이므로 셀의 넓이는 15, 10,
                        75이고, 노드가 선택될 확률은 0.15, 0.10, 0.75다. 맵의 빈 쪽을 향한 노드가 확장의 4분의 3을 받는다. 노드를 무작위로 고르는
                        planner라면 3분의 1이다.
                    </p>
                    <p>
                        일반적으로 트리의 convex hull 위에 있는 노드의 셀은 맵 가장자리까지 뻗고, 내부 노드의 셀은 이웃 노드에 둘러싸여 작다. 트리가 맵에 비해
                        작은 동안에는 넓이의 대부분이 경계 노드의 몫이므로 트리는 <em>아직 탐사하지 않은 쪽으로</em> 자란다. 이름의
                        "rapidly-exploring"이 이 성질을 가리킨다. 트리가 맵을 채우고 나면 셀의 크기가 비슷해지고, 확장은 내부를 다듬는 데 쓰인다.
                    </p>
                    <p>
                        셀은 장애물을 고려하지 않는다. 벽에 붙은 노드가 벽 너머의 넓은 셀을 차지하면 계속 선택되면서 매번 실패할 수 있다. sandbox의 bug
                        trap은 이 경우를 보여 주는 맵이다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Probabilistically complete</strong>: if a path with positive clearance exists, the failure
probability decays exponentially with the number of iterations (Kleinbort et al., 2019). The bound is
derived below.</li>
                    <li><strong>Not optimal, even asymptotically</strong>: Karaman &amp;
                        Frazzoli (2011) proved that the cost of the best path in the RRT tree
                        converges almost surely to a value above the optimum. A node keeps the parent it was given when it was
added, so later samples cannot straighten an existing path. RRT* removes this restriction.</li>
                    <li><strong>Single-query</strong>: the whole tree is rooted at this
                        start, so a new start needs a new tree.</li>
                    <li><strong>Cost</strong>: with the linear nearest-neighbor search used
                        here, iteration <InlineMath math="k"/> costs{" "}
                        <InlineMath math="O(k)"/> distance computations,{" "}
                        <InlineMath math="O(n^2)"/> in total. A k-d tree brings this down to
                        about <InlineMath math="O(n \log n)"/>.</li>
                </ul>}
                ko={<ul>
                    <li><strong>probabilistically complete</strong>: clearance가 양수인 경로가 있으면 실패 확률은 반복 수에 대해 지수적으로 줄어든다(Kleinbort et
al., 2019). 아래에서 상한을 유도한다.</li>
                    <li><strong>점근적으로도 최적이 아니다</strong>: Karaman &amp;
                        Frazzoli(2011)는 RRT 트리 안 최선 경로의 비용이 확률 1로 최적보다 큰 값에 수렴함을 증명했다. 노드는 추가될 때 정해진 부모를 끝까지 유지하므로, 이후의 sample이 이미 만들어진 경로를 곧게 펼 수 없다. RRT*는
이 제약을 없앤다.</li>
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
            <Proof title={t("Probabilistic completeness, with a bound on the number of iterations", "Probabilistic completeness와 반복 수의 상한")}>
                <T
                    en={<>
                        <p>
                            The argument follows Kleinbort et al. (2019). <strong>Assumptions.</strong> A
                            path <InlineMath math="\sigma"/> of length <InlineMath math="L"/> with
                            clearance <InlineMath math="\delta_c > 0"/> ends at the goal. Samples are
                            independent, and each is uniform over the space <InlineMath math="X"/> with
                            probability at least <InlineMath math="1 - b"/>,
                            where <InlineMath math="b < 1"/> is the goal bias.
                            Set <InlineMath math="\delta = \min\{\delta_c, \delta_g\}"/> and <InlineMath math="\nu = \min\{\delta, \eta\}"/>.
                            Place
                            points <InlineMath math="x_0 = q_s, \dots, x_m = q_g"/> on <InlineMath math="\sigma"/> at
                            most <InlineMath math="\nu/5"/> apart, so
                            that <InlineMath math="m = \lceil 5L/\nu \rceil"/>, and
                            let <InlineMath math="B_i"/> be the ball of
                            radius <InlineMath math="\nu/5"/> around <InlineMath math="x_i"/>.
                        </p>
                        <p>
                            <strong>Claim.</strong> If the tree has a
                            vertex <InlineMath math="v \in B_i"/> and <InlineMath math="x_{\text{rand}} \in B_{i+1}"/>,
                            then the iteration adds <InlineMath math="x_{\text{rand}}"/> itself to the tree.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            이 논증은 Kleinbort et al.(2019)을
                            따른다. <strong>가정.</strong> 길이 <InlineMath math="L"/>,
                            clearance <InlineMath math="\delta_c > 0"/>인 경로 <InlineMath math="\sigma"/>가
                            goal에서 끝난다. sample은 독립이고, 각 sample은 <InlineMath math="1 - b"/> 이상의 확률로
                            공간 <InlineMath math="X"/>에서 균일하게 뽑힌다. <InlineMath math="b < 1"/>는 goal
                            bias다. <InlineMath math="\delta = \min\{\delta_c, \delta_g\}"/>, <InlineMath math="\nu = \min\{\delta, \eta\}"/>라
                            하자. <InlineMath math="\sigma"/> 위에
                            점 <InlineMath math="x_0 = q_s, \dots, x_m = q_g"/>를
                            간격 <InlineMath math="\nu/5"/> 이하로
                            놓으면 <InlineMath math="m = \lceil 5L/\nu \rceil"/>이다. <InlineMath math="B_i"/>는 <InlineMath math="x_i"/>를
                            중심으로 하는 반지름 <InlineMath math="\nu/5"/>의 공이다.
                        </p>
                        <p>
                            <strong>주장.</strong> 트리에 <InlineMath math="v \in B_i"/>인 vertex가
                            있고 <InlineMath math="x_{\text{rand}} \in B_{i+1}"/>이면, 이번
                            반복은 <InlineMath math="x_{\text{rand}}"/> 자체를 트리에 추가한다.
                        </p>
                    </>}
                />
                <BlockMath math="\begin{aligned} \lVert x_{\text{near}} - x_{\text{rand}} \rVert &\le \lVert v - x_{\text{rand}} \rVert \le \tfrac{\nu}{5} + \tfrac{\nu}{5} + \tfrac{\nu}{5} = \tfrac{3\nu}{5} < \eta \\ \lVert x_{\text{near}} - x_i \rVert &\le \lVert x_{\text{near}} - x_{\text{rand}} \rVert + \lVert x_{\text{rand}} - x_i \rVert \le \tfrac{3\nu}{5} + \tfrac{2\nu}{5} = \nu \le \delta \end{aligned}"/>
                <Terms items={[
                    ["v", t("the tree vertex in B_i. The nearest vertex x_near may be a different one, but it is at least as close to the sample", "B_i 안에 있는 트리 vertex. 가장 가까운 vertex x_near는 다른 것일 수 있지만 sample까지의 거리는 v보다 크지 않다")],
                    ["x_{\\text{rand}},\\ x_{\\text{near}}", t("the sample and its nearest tree vertex", "sample과 가장 가까운 트리 vertex")],
                    ["\\nu", t("min{δ, η}, where δ is the smaller of clearance and goal radius", "min{δ, η}. δ는 clearance와 goal 반경 중 작은 값이다")],
                    ["\\eta", t("step size", "step size")],
                ]}/>
                <T
                    en={<>
                        <p>
                            The first line shows that steering reaches the sample. The second shows
                            that <InlineMath math="x_{\text{near}}"/> and <InlineMath math="x_{\text{rand}}"/> both
                            lie in the ball of
                            radius <InlineMath math="\delta"/> around <InlineMath math="x_i"/>, which is
                            free and convex, so the segment is free. The tree starts
                            in <InlineMath math="B_0"/>, and vertices are never removed.
                            After <InlineMath math="m"/> successes it has a vertex
                            in <InlineMath math="B_m"/>, inside the goal region.
                        </p>
                        <p>
                            Each iteration succeeds with probability at least <InlineMath math="p"/>,
                            whatever happened before. The number of successes
                            in <InlineMath math="k"/> iterations is therefore at least as large as a
                            binomial variable with
                            parameters <InlineMath math="k"/> and <InlineMath math="p"/>, and the Chernoff
                            bound for its lower tail gives, for <InlineMath math="kp > m"/>,
                        </p>
                    </>}
                    ko={<>
                        <p>
                            첫 줄은 steer가 sample에 닿는다는 뜻이다. 둘째
                            줄은 <InlineMath math="x_{\text{near}}"/>와 <InlineMath math="x_{\text{rand}}"/>가
                            모두 <InlineMath math="x_i"/>를 중심으로 하는 반지름 <InlineMath math="\delta"/>의 공 안에 있다는
                            뜻이다. 이 공은 free이고 볼록하므로 두 점을 잇는 선분에 충돌이 없다. 트리는 <InlineMath math="B_0"/>에서 시작하고
                            vertex는 제거되지 않는다. <InlineMath math="m"/>번 성공하면 goal 영역
                            안의 <InlineMath math="B_m"/>에 vertex가 생긴다.
                        </p>
                        <p>
                            각 반복은 이전 결과와 관계없이 <InlineMath math="p"/> 이상의 확률로 성공한다.
                            따라서 <InlineMath math="k"/>번 반복에서의 성공 횟수는
                            parameter가 <InlineMath math="k"/>, <InlineMath math="p"/>인 이항 분포보다 확률적으로 작지 않다.
                            이항 분포의 아래쪽 꼬리에 Chernoff bound를 쓰면 <InlineMath math="kp > m"/>일 때 다음을 얻는다.
                        </p>
                    </>}
                />
                <BlockMath math={t(
                    "\\begin{gathered} \\Pr[\\text{no solution after } k] \\le \\exp\\!\\left(-\\frac{(kp - m)^2}{2kp}\\right), \\\\ p = (1-b)\\,\\frac{\\zeta_d (\\nu/5)^d}{\\mu(X)}, \\quad m = \\left\\lceil \\frac{5L}{\\nu} \\right\\rceil \\end{gathered}",
                    "\\begin{gathered} \\Pr[k \\text{번 반복 후에도 해가 없음}] \\le \\exp\\!\\left(-\\frac{(kp - m)^2}{2kp}\\right), \\\\ p = (1-b)\\,\\frac{\\zeta_d (\\nu/5)^d}{\\mu(X)}, \\quad m = \\left\\lceil \\frac{5L}{\\nu} \\right\\rceil \\end{gathered}",
                )}/>
                <Terms items={[
                    ["k", t("number of iterations", "반복 횟수")],
                    ["p", t("lower bound on the success probability of one iteration", "반복 한 번이 성공할 확률의 하한")],
                    ["m", t("number of balls to pass", "지나야 하는 공의 수")],
                    ["b", t("goal bias", "goal bias")],
                    ["\\zeta_d,\\ \\mu(X)", t("volume of the unit ball and of the sampled space", "단위 공과 sampling 공간의 부피")],
                ]}/>
                <T
                    en={<p>
                        The right side decays exponentially
                        in <InlineMath math="k"/>. <InlineMath math="\blacksquare"/> For <InlineMath math="L = 12"/>, <InlineMath math="\nu = 0.5"/>, <InlineMath math="\mu(X) = 100"/> and <InlineMath math="b = 0"/> we
                        get <InlineMath math="m = 120"/> and <InlineMath math="p = \pi(0.1)^2/100 = 3.14 \times 10^{-4}"/>,
                        so the argument expects about <InlineMath math="m/p \approx 382{,}000"/> iterations.
                        RRT needs hundreds on maps of this size. The proof counts only samples in the next
                        ball, and the Voronoi bias lets almost every other sample extend the tree as well.
                    </p>}
                    ko={<p>
                        우변은 <InlineMath math="k"/>에 대해 지수적으로
                        줄어든다. <InlineMath math="\blacksquare"/> <InlineMath math="L = 12"/>, <InlineMath math="\nu = 0.5"/>, <InlineMath math="\mu(X) = 100"/>, <InlineMath math="b = 0"/>이면 <InlineMath math="m = 120"/>, <InlineMath math="p = \pi(0.1)^2/100 = 3.14 \times 10^{-4}"/>이므로
                        이 논증이 예상하는 반복 수는 약 <InlineMath math="m/p \approx 382{,}000"/>번이다. 이 크기의 맵에서 RRT는 실제로
                        수백 번이면 충분하다. 증명은 다음 공에 떨어진 sample만 세지만, Voronoi bias 때문에 다른 sample도 거의 모두 트리를 확장한다.
                    </p>}
                />
            </Proof>
            <Proof title={t("Why RRT is not asymptotically optimal (outline)", "RRT가 asymptotically optimal하지 않은 이유 (개요)")}>
                <T
                    en={<>
                        <p>
                            This is the structure of the proof in Appendix B of Karaman and Frazzoli (2011),
                            which treats the case without obstacles and with a
                            large <InlineMath math="\eta"/>. One such case is enough to refute asymptotic
                            optimality. The tree is assumed to keep growing after the first solution. Call
                            the <InlineMath math="k"/>-th child <InlineMath math="x_k"/> of the root
                            together with its descendants the <InlineMath math="k"/>-th branch, and
                            let <InlineMath math="\Gamma(x_k)"/> be the cost of the best path to the goal
                            that goes straight from the root to <InlineMath math="x_k"/> first.
                        </p>
                        <ol>
                            <li><strong>No finite set of branches suffices.</strong> A path in
                            branch <InlineMath math="k"/> costs at least <InlineMath math="\Gamma(x_k)"/>,
                            because the edge from the root to <InlineMath math="x_k"/> never changes. A
                            random <InlineMath math="x_k"/> lies exactly on an optimal path with probability
                            zero, so <InlineMath math="\Gamma(x_k) > c^*"/> for
                            every <InlineMath math="k"/> with probability one. If
                            only <InlineMath math="K"/> branches ever leave a small ball around the root,
                            the best cost stays above</li>
                        </ol>
                    </>}
                    ko={<>
                        <p>
                            Karaman과 Frazzoli(2011) 부록 B에 있는 증명의 구조다. 장애물이 없고 <InlineMath math="\eta"/>가 큰
                            경우를 다룬다. asymptotic optimality를 반증하는 데는 이런 경우 하나로 충분하다. 트리는 첫 해를 찾은 뒤에도 계속 자란다고
                            가정한다. 뿌리의 <InlineMath math="k"/>번째 자식 <InlineMath math="x_k"/>와 그 자손
                            전체를 <InlineMath math="k"/>번째 가지라고 하고, 뿌리에서 <InlineMath math="x_k"/>로 곧장 간 다음
                            goal로 가는 가장 좋은 경로의 비용을 <InlineMath math="\Gamma(x_k)"/>라 하자.
                        </p>
                        <ol>
                            <li><strong>유한 개의 가지로는 부족하다.</strong> 뿌리에서 <InlineMath math="x_k"/>로 가는 edge는
                            바뀌지 않으므로 <InlineMath math="k"/>번째 가지에 있는 경로의
                            비용은 <InlineMath math="\Gamma(x_k)"/> 이상이다. 무작위 점 <InlineMath math="x_k"/>가 최적 경로
                            위에 정확히 놓일 확률은 0이므로, 확률 1로
                            모든 <InlineMath math="k"/>에서 <InlineMath math="\Gamma(x_k) > c^*"/>이다. 뿌리 주위의 작은
                            공을 벗어나는 가지가 <InlineMath math="K"/>개뿐이라면 최선 비용은 다음 값보다 작아지지 않는다.</li>
                        </ol>
                    </>}
                />
                <BlockMath math="\min_{1 \le k \le K} \Gamma(x_k) \;>\; c^*"/>
                <Terms items={[
                    ["x_k", t("k-th child of the root", "뿌리의 k번째 자식")],
                    ["\\Gamma(x_k)", t("cost of the best path root → x_k → goal", "뿌리 → x_k → goal 경로 중 가장 좋은 것의 비용")],
                    ["K", t("number of branches that ever leave the ball", "공을 벗어나는 가지의 수")],
                    ["c^*", t("optimal cost", "최적 비용")],
                ]}/>
                <T
                    en={<>
                        <ol start={2}>
                            <li><strong>Late branches stay small.</strong> The root becomes the nearest node
                            of the <InlineMath math="n"/>-th sample with
                            probability <InlineMath math="1/n"/>, and the new edge then has expected length
                            of order <InlineMath math="n^{-1/d}"/>. Later descendants of a late branch are
                            added at distances of the same shrinking order. The paper shows that the
                            expected length of the longest path in branch <InlineMath math="k"/> tends to
                            zero as <InlineMath math="k"/> grows, and concludes that with probability one
                            only finitely many branches leave the ball.</li>
                            <li>Steps 1 and 2 together contradict convergence
                            to <InlineMath math="c^*"/>. <InlineMath math="\blacksquare"/></li>
                        </ol>
                        <p>
                            Near the root the tree has therefore committed to finitely many directions, and
                            none of them is exactly the optimal one. Rewiring in RRT* breaks step 1, since
                            the parent of a node can change later.
                        </p>
                    </>}
                    ko={<>
                        <ol start={2}>
                            <li><strong>늦게 생긴 가지는 작다.</strong> <InlineMath math="n"/>번째 sample의 가장 가까운 노드가
                            뿌리일 확률은 <InlineMath math="1/n"/>이고, 그때 새 edge 길이의
                            기댓값은 <InlineMath math="n^{-1/d}"/> 차수다. 늦게 생긴 가지에 이후 붙는 자손도 같은 차수로 줄어드는 거리에
                            추가된다. 논문은 <InlineMath math="k"/>번째 가지에서 가장 긴 경로의 기대 길이가 <InlineMath math="k"/>가
                            커질수록 0으로 감을 보이고, 확률 1로 유한 개의 가지만 공을 벗어난다고 결론짓는다.</li>
                            <li>1과 2를 합치면 <InlineMath math="c^*"/>로의 수렴에
                            모순이다. <InlineMath math="\blacksquare"/></li>
                        </ol>
                        <p>
                            곧 트리는 뿌리 근처에서 유한 개의 방향으로 고정되고, 그중 정확히 최적인 방향은 없다. RRT*의 rewiring은 노드의 부모를 나중에 바꿀
                            수 있게 하므로 1이 더는 성립하지 않는다.
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("Step Size and Goal Bias", "Step size와 goal bias")}</h2>
            <T
                en={<p>
                    The two parameters act on different parts of the loop. The table reports the sandbox
                    engine on the bug-trap map, seeds 1 to 20, at most 4000 iterations, goal tolerance 0.3.
                    Iterations and path cost are averages over the successful runs.
                </p>}
                ko={<p>
                    두 parameter는 루프의 서로 다른 부분에 작용한다. 표는 sandbox 엔진을 bug trap 맵에서 seed 1–20, 최대 4000회 반복,
                    goal 허용 오차 0.3으로 돌린 결과다. 반복 수와 경로 비용은 성공한 실행의 평균이다.
                </p>}
            />
            <table>
                <thead>
                <tr><th>{t("Setting", "설정")}</th><th>{t("Successes", "성공")}</th><th>{t("Iterations", "반복")}</th><th>{t("Path cost", "경로 비용")}</th></tr>
                </thead>
                <tbody>
                <tr><td>η = 0.5, bias 0</td><td>19 / 20</td><td>1825</td><td>33.7</td></tr>
                <tr><td>η = 0.5, bias 0.05</td><td>20 / 20</td><td>812</td><td>31.7</td></tr>
                <tr><td>η = 0.5, bias 0.2</td><td>20 / 20</td><td>831</td><td>31.5</td></tr>
                <tr><td>η = 0.5, bias 0.5</td><td>20 / 20</td><td>1277</td><td>31.1</td></tr>
                <tr><td>η = 0.25, bias 0.05</td><td>20 / 20</td><td>1629</td><td>31.9</td></tr>
                <tr><td>η = 1, bias 0.05</td><td>20 / 20</td><td>380</td><td>32.5</td></tr>
                <tr><td>η = 2, bias 0.05</td><td>20 / 20</td><td>177</td><td>32.6</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        <strong>Goal bias.</strong> When the way to the goal is blocked, a goal sample
                        selects the same nearest node and the same blocked segment until some other
                        extension brings a node closer. Those iterations add nothing. With
                        bias <InlineMath math="b"/> about that fraction of the work is lost inside the trap,
                        which is why 0.5 is slower than 0.05. Without any bias the tree must hit the goal
                        region by chance.
                    </p>
                    <p>
                        <strong>Step size.</strong> In this open map a
                        doubled <InlineMath math="\eta"/> roughly halves the number of iterations. The gain
                        ends when <InlineMath math="\eta"/> exceeds the width of the free space around the
                        tree. Longer segments are then blocked more often, and an extension is rejected as a
                        whole even if its first part is free. A small <InlineMath math="\eta"/> costs more
                        nodes, and nearest-neighbor work grows with the square of their number. A practical
                        starting point is a value near the smallest passage width that matters.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>Goal bias.</strong> goal로 가는 길이 막혀 있으면, 다른 확장이 더 가까운 노드를 만들 때까지 goal sample은
                        같은 노드와 같은 막힌 선분을 고른다. 이런 반복은 아무것도 추가하지 못한다. trap 안에서는 대략
                        bias <InlineMath math="b"/>만큼의 작업이 낭비되므로 0.5가 0.05보다 느리다. bias가 없으면 트리가 goal 영역을 우연히
                        맞혀야 한다.
                    </p>
                    <p>
                        <strong>Step size.</strong> 이 맵처럼 넓은 곳에서는 <InlineMath math="\eta"/>를 두 배로 키우면 반복 수가
                        대략 절반이 된다. <InlineMath math="\eta"/>가 트리 주변 free 공간의 폭보다 커지면 이득이 사라진다. 긴 선분은 더 자주
                        막히고, 앞부분이 비어 있어도 확장 전체가 거부되기 때문이다. <InlineMath math="\eta"/>가 작으면 노드가 많이 필요하고,
                        nearest-neighbor 계산은 노드 수의 제곱으로 늘어난다. 실제로는 지나야 하는 가장 좁은 통로의 폭과 비슷한 값에서 시작하는 것이 무난하다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox starts the tree inside a bug trap whose only exit faces away
                    from the goal. Pure exploration (bias 0) takes 1825 iterations on average to reach the goal, and a 5% bias
takes 812. A larger
                    η makes the tree advance in longer strides. The replay below shows the
                    repository demo on the benchmark maps.
                </p>}
                ko={<p>
                    sandbox의 트리는 유일한 출구가 goal 반대쪽으로 난 bug trap 안에서
                    시작한다. 순수 탐사(bias 0)로는 goal에 닿는 데 평균 1825번, 5% bias로는 812번 반복한다. η를 키우면 트리가 한 번에 더 멀리 뻗는다.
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
                <li>
                    M. Kleinbort, K. Solovey, Z. Littlefield, K. E. Bekris, D. Halperin,{" "}
                    <a href="https://doi.org/10.1109/LRA.2018.2888947" target="_blank" rel="noopener noreferrer">
                        <em>Probabilistic Completeness of RRT for Geometric and Kinodynamic Planning with Forward Propagation</em>
                    </a>,
                    IEEE Robotics and Automation Letters 4(2), 2019.
                </li>
                <li>
                    S. R. Lindemann, S. M. LaValle,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.2004.1308755" target="_blank" rel="noopener noreferrer">
                        <em>Incrementally Reducing Dispersion by Increasing Voronoi Bias in RRTs</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation (ICRA), pp. 3251–3257, 2004.
                </li>
            </ol>
        </>
    )
}

export default Rrt
