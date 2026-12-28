import {T, useTr} from "../../../../libs/i18n";
import Proof from "../../../../components/Proof";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import InformedRrtStarSandbox from "../../../../components/panels/global/informed_rrt_star/InformedRrtStarSandbox";
import informedRrtStarPy from "../../../../../../python/navigation/global_planning/sampling/informed_rrt_star.py?raw";
import informedRrtStarCpp from "../../../../../../cpp/src/global_planning/sampling/informed_rrt_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const InformedRrtStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    RRT* keeps sampling the whole map even after it has a solution. Many of
                    those samples land in regions that cannot improve the current path, so the
                    iterations are wasted. Informed RRT* (Gammell, Srinivasa &amp; Barfoot,
                    2014) changes only the sampling step. Once a path of cost{" "}
                    <InlineMath math="c_{\text{best}}"/> exists, it draws samples only from the
                    ellipse of states that could still improve on it. Choose-parent, rewire,
                    and the convergence guarantee stay the same as in RRT*. Because later
                    samples all land in the useful region, the cost usually drops much faster.
                </p>}
                ko={<p>
                    RRT*는 해를 찾은 뒤에도 맵 전체에서 sample을 뽑는다. 그중 상당수는 현재 경로를
                    개선할 수 없는 곳에 떨어져 반복만 낭비한다. Informed RRT*(Gammell, Srinivasa
                    &amp; Barfoot, 2014)는 sampling 단계만 바꾼다. 비용{" "}
                    <InlineMath math="c_{\text{best}}"/>의 경로가 하나 생기면, 그보다 나은 경로가
                    지날 수 있는 상태들의 타원 안에서만 sample을 뽑는다. choose-parent와 rewire,
                    수렴 보장은 RRT*와 같다. 해를 찾은 뒤의 sample이 모두 쓸모 있는 영역에
                    떨어지므로 비용이 대체로 훨씬 빨리 내려간다.
                </p>}
            />

            <h2>{t("The Informed Subset", "informed subset")}</h2>
            <T
                en={<>
                    <p>
                        Suppose we have a solution of cost{" "}
                        <InlineMath math="c_{\text{best}}"/>. Take any state{" "}
                        <InlineMath math="x"/> and consider the cheapest start-to-goal path
                        through it. Each leg is at least as long as its straight line, so the
                        cost is bounded below by
                    </p>
                    <BlockMath math="f(x) = \lVert x - x_{\text{start}} \rVert + \lVert x - x_{\text{goal}} \rVert"/>
                    <Terms items={[
                        ["x", "any candidate state in the plane"],
                        ["x_{\\text{start}}", "the start state (one focus of the ellipse)"],
                        ["x_{\\text{goal}}", "the goal state (the other focus)"],
                        ["f(x)", <><strong>the new term</strong>: the straight-line lower bound on any start→goal path through <InlineMath math="x"/>. The actual cost can only be equal or higher</>],
                    ]}/>
                    <p>
                        If <InlineMath math="f(x) > c_{\text{best}}"/>, no path through{" "}
                        <InlineMath math="x"/> can beat the current solution, so a sample
                        there is wasted. The states that might still help are
                    </p>
                    <BlockMath math="\mathcal{X}_f = \bigl\{\, x : \lVert x - x_{\text{start}} \rVert + \lVert x - x_{\text{goal}} \rVert \le c_{\text{best}} \,\bigr\}"/>
                    <Terms items={[
                        ["\\mathcal{X}_f", <><strong>the new term</strong>: the informed subset, the states whose lower bound <InlineMath math="f(x)"/> does not exceed the current best cost</>],
                        ["x_{\\text{start}}", "the start state (focus)"],
                        ["x_{\\text{goal}}", "the goal state (focus)"],
                        ["c_{\\text{best}}", "the cost of the current best solution"],
                    ]}/>
                    <p>
                        An ellipse is the set of points whose distances to two foci have a
                        constant sum. So <InlineMath math="\mathcal{X}_f"/> is a filled ellipse
                        with foci <InlineMath math="x_{\text{start}}"/> and{" "}
                        <InlineMath math="x_{\text{goal}}"/>. Its major axis has length{" "}
                        <InlineMath math="c_{\text{best}}"/>, and its width follows from the
                        distance between the foci:
                    </p>
                    <BlockMath math="a = \frac{c_{\text{best}}}{2}, \qquad b = \frac{\sqrt{c_{\text{best}}^2 - c_{\min}^2}}{2}, \qquad c_{\min} = \lVert x_{\text{goal}} - x_{\text{start}} \rVert"/>
                    <Terms items={[
                        ["a", "semi-major axis, half the best cost"],
                        ["b", "semi-minor axis, i.e. how far the ellipse extends to each side of the straight line"],
                        ["c_{\\text{best}}", "the cost of the current best solution"],
                        ["c_{\\min}", <><strong>the new term</strong>: the straight-line distance between the two foci. No solution can cost less than this</>],
                    ]}/>
                    <p>
                        As <InlineMath math="c_{\text{best}}"/> drops toward{" "}
                        <InlineMath math="c_{\min}"/>, the ellipse narrows to the segment
                        between start and goal, and samples concentrate there. A better path
                        shrinks the region, and a smaller region makes better paths easier to
                        find.
                    </p>
                </>}
                ko={<>
                    <p>
                        비용 <InlineMath math="c_{\text{best}}"/>의 해를 이미 찾았다고 하자.
                        임의의 상태 <InlineMath math="x"/>를 지나는 시작→목표 경로 중 가장 싼
                        경우를 본다. 각 구간은 적어도 직선 길이만큼 들기 때문에 그 비용의
                        하한은 다음과 같다.
                    </p>
                    <BlockMath math="f(x) = \lVert x - x_{\text{start}} \rVert + \lVert x - x_{\text{goal}} \rVert"/>
                    <Terms items={[
                        ["x", "평면 위 임의의 후보 상태"],
                        ["x_{\\text{start}}", "시작 상태 (타원의 한 초점)"],
                        ["x_{\\text{goal}}", "목표 상태 (다른 초점)"],
                        ["f(x)", <><strong>새로 추가된 항</strong>: <InlineMath math="x"/>를 지나는 시작→목표 경로의 직선 하한. 실제 비용은 이 값보다 작을 수 없다</>],
                    ]}/>
                    <p>
                        <InlineMath math="f(x) > c_{\text{best}}"/>이면{" "}
                        <InlineMath math="x"/>를 지나는 어떤 경로도 현재 해보다 나을 수 없다.
                        거기 떨어진 sample은 낭비다. 아직 도움이 될 수 있는 상태는 다음 집합에
                        속한다.
                    </p>
                    <BlockMath math="\mathcal{X}_f = \bigl\{\, x : \lVert x - x_{\text{start}} \rVert + \lVert x - x_{\text{goal}} \rVert \le c_{\text{best}} \,\bigr\}"/>
                    <Terms items={[
                        ["\\mathcal{X}_f", <><strong>새로 추가된 항</strong>: informed subset. 하한 <InlineMath math="f(x)"/>가 현재 최선 비용을 넘지 않는 상태들</>],
                        ["x_{\\text{start}}", "시작 상태 (초점)"],
                        ["x_{\\text{goal}}", "목표 상태 (초점)"],
                        ["c_{\\text{best}}", "현재 최선 해의 비용"],
                    ]}/>
                    <p>
                        타원은 두 초점까지의 거리 합이 일정한 점들의 집합이다. 따라서{" "}
                        <InlineMath math="\mathcal{X}_f"/>는{" "}
                        <InlineMath math="x_{\text{start}}"/>와{" "}
                        <InlineMath math="x_{\text{goal}}"/>을 초점으로 하는 속이 찬 타원이다.
                        장축의 길이는 <InlineMath math="c_{\text{best}}"/>이고, 폭은 초점 사이
                        거리로 정해진다.
                    </p>
                    <BlockMath math="a = \frac{c_{\text{best}}}{2}, \qquad b = \frac{\sqrt{c_{\text{best}}^2 - c_{\min}^2}}{2}, \qquad c_{\min} = \lVert x_{\text{goal}} - x_{\text{start}} \rVert"/>
                    <Terms items={[
                        ["a", "장반경. 현재 최선 비용의 절반이다"],
                        ["b", "단반경. 타원이 직선에서 양옆으로 얼마나 벌어지는지를 나타낸다"],
                        ["c_{\\text{best}}", "현재 최선 해의 비용"],
                        ["c_{\\min}", <><strong>새로 추가된 항</strong>: 두 초점 사이의 직선 거리. 어떤 해의 비용도 이보다 작을 수 없다</>],
                    ]}/>
                    <p>
                        <InlineMath math="c_{\text{best}}"/>가 <InlineMath math="c_{\min}"/>{" "}
                        쪽으로 내려갈수록 타원은 시작과 목표를 잇는 선분에 가깝게 좁아지고,
                        sample도 그 안에 몰린다. 경로가 좋아지면 영역이 줄고, 영역이 줄면 더 나은
                        경로를 찾기 쉬워진다.
                    </p>
                </>}
            />
            <h3>{t("Deriving the axes", "축 길이의 유도")}</h3>
            <T
                en={<p>
                    Put the origin at the midpoint of start and goal and the first axis along the line
                    between them. The foci are
                    then <InlineMath math="(\pm e, 0)"/> with <InlineMath math="e = c_{\min}/2"/>. For a
                    point <InlineMath math="(x, y)"/> let <InlineMath math="p"/> and <InlineMath math="m"/> be
                    the distances to the left and right focus, and let <InlineMath math="s = p + m"/>.
                    Subtracting the squares gives <InlineMath math="p^2 - m^2 = 4ex"/>,
                    so <InlineMath math="p - m = 4ex/s"/> and <InlineMath math="p = s/2 + 2ex/s"/>. Squaring
                    and inserting <InlineMath math="p^2 = (x+e)^2 + y^2"/> cancels the
                    terms <InlineMath math="2ex"/>:
                </p>}
                ko={<p>
                    시작과 목표의 중점을 원점으로, 둘을 잇는 직선을 첫째 축으로 잡는다.
                    초점은 <InlineMath math="(\pm e, 0)"/>이고 <InlineMath math="e = c_{\min}/2"/>다.
                    점 <InlineMath math="(x, y)"/>에서 왼쪽과 오른쪽 초점까지의
                    거리를 <InlineMath math="p"/>, <InlineMath math="m"/>이라 하고 <InlineMath math="s = p + m"/>이라
                    하자. 제곱의
                    차에서 <InlineMath math="p^2 - m^2 = 4ex"/>이므로 <InlineMath math="p - m = 4ex/s"/>, <InlineMath math="p = s/2 + 2ex/s"/>다.
                    이를 제곱하고 <InlineMath math="p^2 = (x+e)^2 + y^2"/>을 넣으면 <InlineMath math="2ex"/> 항이 소거된다.
                </p>}
            />
            <BlockMath math="\frac{s^2}{4} + \frac{4e^2x^2}{s^2} = x^2 + e^2 + y^2 \quad\Longrightarrow\quad \frac{x^2}{s^2/4} + \frac{y^2}{(s^2 - c_{\min}^2)/4} = 1"/>
            <Terms items={[
                ["s", t("sum of the distances to start and goal, the value f(x) of the point", "시작과 목표까지의 거리의 합. 그 점의 f(x) 값이다")],
                ["e", t("half the distance between the foci, c_min/2", "초점 사이 거리의 절반. c_min/2")],
                ["x,\\ y", t("coordinates along and across the start–goal line, measured from its midpoint", "중점에서 잰, 시작–목표 직선 방향과 그에 수직인 방향의 좌표")],
            ]}/>
            <T
                en={<p>
                    Every value of <InlineMath math="s"/> gives one ellipse, and the ellipses are nested.
                    The condition <InlineMath math="s \le c_{\text{best}}"/> is therefore the filled ellipse
                    with the semi-axes <InlineMath math="a"/> and <InlineMath math="b"/> above.
                    In <InlineMath math="n"/> dimensions the set is symmetric about the start–goal line, so
                    all <InlineMath math="n-1"/> transverse semi-axes equal <InlineMath math="b"/>. The
                    paper calls this shape a prolate hyperspheroid.
                </p>}
                ko={<p>
                    <InlineMath math="s"/>의 값마다 타원이 하나 나오고, 이 타원들은 서로 포개져 있다. 따라서
                    조건 <InlineMath math="s \le c_{\text{best}}"/>는 반축이
                    위의 <InlineMath math="a"/>, <InlineMath math="b"/>인 속이 찬
                    타원이다. <InlineMath math="n"/>차원에서는 이 집합이 시작–목표 직선에 대해 대칭이므로, 직선에 수직인
                    반축 <InlineMath math="n-1"/>개가 모두 <InlineMath math="b"/>다. 논문은 이 모양을 prolate
                    hyperspheroid라고 부른다.
                </p>}
            />
            <h3>{t("Sampling the ellipse directly", "타원에서 직접 sample 뽑기")}</h3>
            <T
                en={<p>
                    A uniform point of the unit disk is stretched by the semi-axes, rotated onto the
                    start–goal direction and moved to the midpoint:
                </p>}
                ko={<p>
                    단위 원판의 균일한 점을 반축만큼 늘이고, 시작–목표 방향으로 회전하고, 중점으로 옮긴다.
                </p>}
            />
            <BlockMath math="x = R(\theta) \begin{bmatrix} a & 0 \\ 0 & b \end{bmatrix} z + x_c, \qquad z = \sqrt{U_1}\begin{bmatrix} \cos 2\pi U_2 \\ \sin 2\pi U_2 \end{bmatrix}"/>
            <Terms items={[
                ["U_1,\\ U_2", t("independent uniform numbers in [0, 1)", "[0, 1)에서 독립으로 뽑은 균일 난수")],
                ["z", t("uniform point of the unit disk", "단위 원판의 균일한 점")],
                ["a,\\ b", t("semi-axes of the ellipse", "타원의 반축")],
                ["R(\\theta)", t("rotation by the direction θ of the vector from start to goal", "시작에서 목표로 가는 벡터의 방향 θ만큼의 회전")],
                ["x_c", t("midpoint of start and goal", "시작과 목표의 중점")],
            ]}/>
            <T
                en={<>
                    <p>
                        <strong>Why this is uniform.</strong> A uniform point of the disk falls within
                        radius <InlineMath math="\rho"/> with
                        probability <InlineMath math="\pi\rho^2/\pi = \rho^2"/>,
                        and <InlineMath math="\Pr[\sqrt{U_1} \le \rho] = \rho^2"/> as required.
                        Using <InlineMath math="U_1"/> itself would put half of the points into the inner
                        disk of radius 1/2, which has a quarter of the area. The map
                        from <InlineMath math="z"/> to <InlineMath math="x"/> is linear apart from the
                        shift, and it multiplies every area by the
                        constant <InlineMath math="|\det| = ab"/>. For any region <InlineMath math="S"/> of
                        the ellipse the probability is the area of its preimage divided
                        by <InlineMath math="\pi"/>, which is <InlineMath math="\mu(S)/(\pi a b)"/>, the
                        fraction of the ellipse that <InlineMath math="S"/> covers.
                    </p>
                    <p>
                        <strong>Example.</strong> Let start and goal
                        be <InlineMath math="(0,0)"/> and <InlineMath math="(10,0)"/> and <InlineMath math="c_{\text{best}} = 12"/>.
                        Then <InlineMath math="a = 6"/>, <InlineMath math="b = \sqrt{144 - 100}/2 = 3.317"/>, <InlineMath math="x_c = (5,0)"/> and <InlineMath math="R = I"/>.
                        With <InlineMath math="U_1 = 0.64"/> and <InlineMath math="U_2 = 0.25"/> we
                        get <InlineMath math="z = (0, 0.8)"/> and <InlineMath math="x = (5, 2.653)"/>. The
                        check is <InlineMath math="f(x) = 2\sqrt{25 + 7.04} = 11.32 \le 12"/>.
                    </p>
                    <p>
                        In <InlineMath math="n"/> dimensions the paper replaces the angle by a rotation
                        matrix obtained from a singular value decomposition. This repository implements the
                        planar case. Its ellipse is not clipped to the map, so samples that fall outside the
                        map or into obstacles are drawn and then rejected by the later checks.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>균일한 이유.</strong> 원판의 균일한 점이 반지름 <InlineMath math="\rho"/> 안에 있을
                        확률은 <InlineMath math="\pi\rho^2/\pi = \rho^2"/>이고, <InlineMath math="\Pr[\sqrt{U_1} \le \rho] = \rho^2"/>으로
                        이와 같다. <InlineMath math="U_1"/>을 그대로 반지름으로 쓰면 넓이가 4분의 1인 반지름 1/2의 원판에 점의 절반이
                        들어간다. <InlineMath math="z"/>에서 <InlineMath math="x"/>로 가는 사상은 평행 이동을 빼면 선형이고, 모든 넓이를
                        상수 <InlineMath math="|\det| = ab"/>배 한다. 타원의 임의의 영역 <InlineMath math="S"/>에 점이 있을
                        확률은 원상의 넓이를 <InlineMath math="\pi"/>로 나눈 값 <InlineMath math="\mu(S)/(\pi a b)"/>이고,
                        이는 <InlineMath math="S"/>가 타원에서 차지하는 비율이다.
                    </p>
                    <p>
                        <strong>예.</strong> 시작과
                        목표가 <InlineMath math="(0,0)"/>, <InlineMath math="(10,0)"/>이고 <InlineMath math="c_{\text{best}} = 12"/>라
                        하자. <InlineMath math="a = 6"/>, <InlineMath math="b = \sqrt{144 - 100}/2 = 3.317"/>, <InlineMath math="x_c = (5,0)"/>, <InlineMath math="R = I"/>다. <InlineMath math="U_1 = 0.64"/>, <InlineMath math="U_2 = 0.25"/>이면 <InlineMath math="z = (0, 0.8)"/>, <InlineMath math="x = (5, 2.653)"/>이다.
                        확인하면 <InlineMath math="f(x) = 2\sqrt{25 + 7.04} = 11.32 \le 12"/>다.
                    </p>
                    <p>
                        논문은 <InlineMath math="n"/>차원에서 각도 대신 singular value decomposition으로 구한 회전 행렬을 쓴다. 이
                        저장소는 평면의 경우만 구현한다. 타원을 맵 경계로 자르지 않으므로, 맵 밖이나 장애물 안에 떨어진 sample도 뽑힌 뒤 이후의 검사에서 걸러진다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Same guarantees as RRT*</strong>: asymptotically optimal and
                        probabilistically complete, under the same condition on the near radius. The informed subset always contains
the optimal path, and samples are uniform on it, so the RRT* argument applies with the subset in place of
the whole space.</li>
                    <li><strong>Faster convergence</strong>: after the first solution every
                        sample falls inside the shrinking ellipse. The effect is largest on wide, open maps where the
                        ellipse covers a small fraction of the free area. On the sandbox map the mean cost
                        over seeds 1 to 20 is 36.37 against 37.01 for RRT* after 1000 iterations, and 35.67
                        against 36.39 after 2000. The straight line has length 35.36.</li>
                    <li><strong>Anytime</strong>: like RRT*, the solution improves whenever a
                        cheaper connection appears.</li>
                    <li><strong>Cost</strong>: the work per iteration is the same as RRT* (one
                        nearest query, a near-set scan, choose-parent and rewire). Sampling
                        the ellipse directly takes <InlineMath math="O(1)"/> and needs no
                        rejection loop.</li>
                    <li><strong>Before the first solution</strong>: it behaves as plain RRT*
                        with goal-biased uniform sampling. The ellipse is undefined until{" "}
                        <InlineMath math="c_{\text{best}}"/> is finite.</li>
                </ul>}
                ko={<ul>
                    <li><strong>RRT*와 같은 보장</strong>: near 반경에 대한 같은 조건에서 asymptotically optimal하고 probabilistically complete하다.
                        informed subset은 항상 최적 경로를 포함하고 sample은 그 위에서 균일하므로, 전체 공간 대신 이 집합에 RRT*의 논증을 적용할 수
                        있다.</li>
                    <li><strong>더 빠른 수렴</strong>: 첫 해 이후의 sample은 모두 점점 줄어드는
                        타원 안에 떨어진다. 타원이
                        free 공간의 작은 일부에 그치는 넓은 맵에서 효과가 가장 크다. sandbox 맵에서 seed 1–20의 평균 비용은 1000회 반복 뒤
                        36.37이고 RRT*는 37.01이다. 2000회 뒤에는 35.67과 36.39다. 직선 길이는 35.36이다.</li>
                    <li><strong>Anytime</strong>: RRT*처럼 더 싼 연결이 나타날 때마다 해가
                        갱신된다.</li>
                    <li><strong>비용</strong>: 반복당 작업량은 RRT*와 같다 (nearest 한 번,
                        near 집합 스캔, choose-parent, rewire). 타원에서 직접 sample을 뽑는 데는{" "}
                        <InlineMath math="O(1)"/>이 들고, rejection 루프가 필요 없다.</li>
                    <li><strong>첫 해 이전</strong>: goal bias가 있는 균일 sample을 쓰는 평범한
                        RRT*로 동작한다. <InlineMath math="c_{\text{best}}"/>가 유한한 값이
                        되기 전에는 타원이 정의되지 않는다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The loop is the same as RRT* except for the sampling line, which maps a
                    point in the unit disk directly into the ellipse (no rejection):
                </p>}
                ko={<p>
                    RRT* 루프에서 sampling 부분만 다르다. 해가 있으면 단위 원판의 점을 타원
                    안으로 직접 옮긴다 (rejection 없음):
                </p>}
            />
            <Pseudocode code={`tree ← {start};  best ← ∞
repeat max_iterations times:
    if best < ∞:                                             # 1
        (angle, radius) ← uniform disk draw
        q_rand ← rotate & scale disk point into ellipse(start, goal, best)
    else:
        q_rand ← goal with probability p, else uniform sample
    q_new ← steer(nearest(q_rand), q_rand, η);  skip if blocked
    N ← tree nodes within near radius of q_new
    parent ← argmin over feasible v ∈ N of cost(v) + ‖v−q_new‖   # 2
    add q_new under parent
    for u ∈ N: reroute u through q_new if cheaper, propagate       # 3
    if q_new reaches goal region and beats best:                  # 4
        best ← that cost;  publish improved path`}/>
            <T
                en={<ol>
                    <li>This is the only new branch. Once{" "}
                        <InlineMath math="c_{\text{best}}"/> is finite, a uniform point in the
                        unit disk is scaled by the semi-axes <InlineMath math="(a, b)"/> and
                        rotated onto the start–goal axis, so it lands uniformly inside the
                        ellipse. The radius is drawn as{" "}
                        <InlineMath math="\sqrt{\text{uniform}}"/> so that points are uniform
                        by area.</li>
                    <li>Choose-parent is the same as in RRT*. A farther neighbor may offer a
                        cheaper route than the nearest node.</li>
                    <li>Rewire is also the same. Neighbors that get cheaper through{" "}
                        <InlineMath math="q_{\text{new}}"/> are re-parented, and the saving
                        propagates down each subtree.</li>
                    <li>There is no early return. Reaching the goal updates the best cost,
                        which shrinks the ellipse for the next iteration.</li>
                </ol>}
                ko={<ol>
                    <li>새로 생긴 분기는 이것뿐이다. <InlineMath math="c_{\text{best}}"/>가
                        유한해지면 단위 원판의 균일한 점을 반축{" "}
                        <InlineMath math="(a, b)"/>로 늘이고 start–goal 축에 맞춰 회전한다.
                        그러면 점이 타원 안에 균일하게 떨어진다. 반지름을{" "}
                        <InlineMath math="\sqrt{\text{uniform}}"/>으로 뽑는 것은 면적에 대해
                        균일하게 하기 위해서다.</li>
                    <li>choose-parent는 RRT*와 같다. nearest 노드보다 더 먼 이웃을 거치는
                        길이 더 쌀 수 있다.</li>
                    <li>rewire도 그대로다. <InlineMath math="q_{\text{new}}"/>를 거치면
                        싸지는 이웃의 부모를 바꾸고, 줄어든 비용을 부분 트리에 전파한다.</li>
                    <li>조기 반환이 없다. goal에 닿으면 최선 비용이 갱신되고, 다음 반복에서
                        sample을 뽑을 타원이 그만큼 줄어든다.</li>
                </ol>}
            />
            <Proof title={t("Why states outside the ellipse cannot improve the solution", "타원 밖의 상태가 해를 개선할 수 없는 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> A solution of cost{" "}
                            <InlineMath math="c_{\text{best}}"/> exists. Let{" "}
                            <InlineMath math="x"/> be any state and{" "}
                            <InlineMath math="\sigma"/> any feasible start→goal path passing
                            through it. Since every leg costs at least its Euclidean length,
                        </p>
                        <BlockMath math="\mathrm{cost}(\sigma) \;\ge\; \lVert x - x_{\text{start}} \rVert + \lVert x - x_{\text{goal}} \rVert \;=\; f(x)"/>
                        <Terms items={[
                            ["\\sigma", <>any feasible path from start to goal through <InlineMath math="x"/></>],
                            ["x", "the state under test"],
                            ["x_{\\text{start}}, x_{\\text{goal}}", "start and goal (the ellipse foci)"],
                            ["f(x)", <>the straight-line lower bound <InlineMath math="\lVert x - x_{\text{start}} \rVert + \lVert x - x_{\text{goal}} \rVert"/></>],
                        ]}/>
                        <p>
                            <strong>Contradiction.</strong> Suppose <InlineMath math="x"/>{" "}
                            lies outside the ellipse, i.e.{" "}
                            <InlineMath math="f(x) > c_{\text{best}}"/>. Chaining with the
                            bound above,
                        </p>
                        <BlockMath math="\mathrm{cost}(\sigma) \;\ge\; f(x) \;>\; c_{\text{best}}"/>
                        <Terms items={[
                            ["\\mathrm{cost}(\\sigma)", <>cost of any path through <InlineMath math="x"/></>],
                            ["f(x)", "the straight-line lower bound at x"],
                            ["c_{\\text{best}}", "the current best cost"],
                        ]}/>
                        <p>
                            So every path through such an <InlineMath math="x"/> is strictly
                            worse than the current solution and can never become the new best.
                            The optimal path, in contrast, lies entirely inside{" "}
                            <InlineMath math="\mathcal{X}_f"/>, since its own cost is{" "}
                            <InlineMath math="\le c_{\text{best}}"/>. Restricting samples to the
                            ellipse therefore discards only states that cannot help.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 비용{" "}
                            <InlineMath math="c_{\text{best}}"/>의 해가 있다. 임의의 상태{" "}
                            <InlineMath math="x"/>와, 그 점을 지나는 임의의 실행 가능한
                            시작→목표 경로 <InlineMath math="\sigma"/>를 생각하자. 모든 구간의
                            비용은 적어도 유클리드 길이만큼이므로
                        </p>
                        <BlockMath math="\mathrm{cost}(\sigma) \;\ge\; \lVert x - x_{\text{start}} \rVert + \lVert x - x_{\text{goal}} \rVert \;=\; f(x)"/>
                        <Terms items={[
                            ["\\sigma", <>시작에서 목표까지 <InlineMath math="x"/>를 지나는 임의의 실행 가능 경로</>],
                            ["x", "검사 대상 상태"],
                            ["x_{\\text{start}}, x_{\\text{goal}}", "시작과 목표 (타원 초점)"],
                            ["f(x)", <>직선 하한 <InlineMath math="\lVert x - x_{\text{start}} \rVert + \lVert x - x_{\text{goal}} \rVert"/></>],
                        ]}/>
                        <p>
                            <strong>모순.</strong> <InlineMath math="x"/>가 타원 밖에 있다고,
                            즉 <InlineMath math="f(x) > c_{\text{best}}"/>라 하자. 위 하한과
                            합치면
                        </p>
                        <BlockMath math="\mathrm{cost}(\sigma) \;\ge\; f(x) \;>\; c_{\text{best}}"/>
                        <Terms items={[
                            ["\\mathrm{cost}(\\sigma)", <><InlineMath math="x"/>를 지나는 임의 경로의 비용</>],
                            ["f(x)", "x에서의 직선 하한"],
                            ["c_{\\text{best}}", "현재 최선 해의 비용"],
                        ]}/>
                        <p>
                            따라서 그런 <InlineMath math="x"/>를 지나는 경로는 모두 현재
                            해보다 비용이 크고, 새로운 최선 해가 될 수 없다. 반면 최적 경로는
                            비용이 <InlineMath math="\le c_{\text{best}}"/>이므로 전부{" "}
                            <InlineMath math="\mathcal{X}_f"/> 안에 있다. sample을 타원으로
                            제한해도 버려지는 것은 도움이 될 수 없는 상태뿐이다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("How Much the Focus Saves", "Sample을 집중해서 얻는 이득")}</h2>
            <T
                en={<p>
                    <strong>Probability of an improving sample.</strong> A state can improve the solution
                    only if it lies in the informed subset. RRT* samples the whole
                    domain <InlineMath math="X"/>, so its chance of drawing such a state is at most the
                    ratio of the volumes:
                </p>}
                ko={<p>
                    <strong>개선할 수 있는 sample의 확률.</strong> 해를 개선할 수 있는 상태는 informed subset 안에만 있다. RRT*는
                    정의역 <InlineMath math="X"/> 전체에서 sample을 뽑으므로, 그런 상태를 뽑을 확률은 부피의 비를 넘지 않는다.
                </p>}
            />
            <BlockMath math={t(
                "\\Pr[\\text{improve}] \\;\\le\\; \\frac{\\mu(\\mathcal X_f)}{\\mu(X)} = \\frac{\\zeta_n\\, c_{\\text{best}} \\left(c_{\\text{best}}^2 - c_{\\min}^2\\right)^{\\frac{n-1}{2}}}{2^n\\, \\mu(X)}",
                "\\Pr[\\text{개선}] \\;\\le\\; \\frac{\\mu(\\mathcal X_f)}{\\mu(X)} = \\frac{\\zeta_n\\, c_{\\text{best}} \\left(c_{\\text{best}}^2 - c_{\\min}^2\\right)^{\\frac{n-1}{2}}}{2^n\\, \\mu(X)}",
            )}/>
            <Terms items={[
                ["\\mu(\\mathcal X_f)", t("volume of the informed subset, ζ_n a b^{n−1}", "informed subset의 부피. ζ_n a b^{n−1}")],
                ["\\mu(X)", t("volume of the sampling domain", "sampling 정의역의 부피")],
                ["\\zeta_n", t("volume of the unit ball in n dimensions, π for n = 2", "n차원 단위 공의 부피. n = 2이면 π")],
                ["c_{\\text{best}},\\ c_{\\min}", t("current best cost and straight-line distance", "현재 최선 비용과 직선거리")],
            ]}/>
            <T
                en={<p>
                    The bound tends to zero as <InlineMath math="c_{\text{best}} \to c_{\min}"/>, which
                    means that uniform sampling becomes less useful exactly as the solution improves.
                    For <InlineMath math="c_{\min} = 10"/> on a 20 × 20 map:
                </p>}
                ko={<p>
                    <InlineMath math="c_{\text{best}} \to c_{\min}"/>이면 이 값은 0으로 간다. 해가 좋아질수록 균일 sampling은
                    쓸모가 줄어든다는 뜻이다. 20 × 20 맵에서 <InlineMath math="c_{\min} = 10"/>이면 다음과 같다.
                </p>}
            />
            <table>
                <thead>
                <tr><th>c_best</th><th>a</th><th>b</th><th>{t("area", "넓이")}</th><th>{t("share of the map", "맵에서의 비율")}</th></tr>
                </thead>
                <tbody>
                <tr><td>12</td><td>6.00</td><td>3.317</td><td>62.5</td><td>15.6%</td></tr>
                <tr><td>11</td><td>5.50</td><td>2.291</td><td>39.6</td><td>9.9%</td></tr>
                <tr><td>10.5</td><td>5.25</td><td>1.601</td><td>26.4</td><td>6.6%</td></tr>
                <tr><td>10.1</td><td>5.05</td><td>0.709</td><td>11.2</td><td>2.8%</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        Drawing from the box around the ellipse and rejecting misses is a simple alternative
                        in the plane, where <InlineMath math="\zeta_2/2^2 = 78.5\%"/> of the draws are
                        accepted. The accepted share <InlineMath math="\zeta_n/2^n"/> falls to 8.1%
                        for <InlineMath math="n = 6"/> and 0.25% for <InlineMath math="n = 10"/>, which is
                        why the direct map matters in high dimension.
                    </p>
                    <p>
                        <strong>Expected progress without obstacles.</strong> Suppose there are no obstacles
                        and the near radius covers the whole subset. Each sample <InlineMath math="x"/> is
                        then joined directly to start and goal, and the new cost
                        is <InlineMath math="f(x)"/>. For uniform <InlineMath math="x"/> the distribution
                        of <InlineMath math="f"/> is a ratio of volumes, and integrating it gives the mean:
                    </p>
                </>}
                ko={<>
                    <p>
                        평면에서는 타원을 둘러싼 사각형에서 뽑고 빗나간 것을 버리는 방법도 간단하다. 뽑은
                        점의 <InlineMath math="\zeta_2/2^2 = 78.5\%"/>를 쓸 수 있다. 이
                        비율 <InlineMath math="\zeta_n/2^n"/>은 <InlineMath math="n = 6"/>에서
                        8.1%, <InlineMath math="n = 10"/>에서 0.25%로 줄어든다. 고차원에서 직접 사상하는 방법이 필요한 이유다.
                    </p>
                    <p>
                        <strong>장애물이 없을 때의 기대 개선량.</strong> 장애물이 없고 near 반경이 subset 전체를 덮는다고 하자. 그러면
                        sample <InlineMath math="x"/>는 시작과 목표에 직접 이어지고 새 비용은 <InlineMath math="f(x)"/>가
                        된다. <InlineMath math="x"/>가 균일하면 <InlineMath math="f"/>의 분포는 부피의 비이고, 이를 적분하면 평균이
                        나온다.
                    </p>
                </>}
            />
            <BlockMath math="\Pr[f \le s] = \frac{s\,(s^2 - c_{\min}^2)^{\frac{n-1}{2}}}{c\,(c^2 - c_{\min}^2)^{\frac{n-1}{2}}}, \qquad \mathbb E[f] = c - \int_{c_{\min}}^{c} \Pr[f \le s]\, ds = \frac{n c^2 + c_{\min}^2}{(n+1)\,c}"/>
            <Terms items={[
                ["c", t("current best cost, short for c_best", "현재 최선 비용. c_best를 줄여 쓴 것이다")],
                ["f", t("cost of the path start → x → goal for a uniform sample x of the subset", "subset의 균일 sample x에 대한 시작 → x → 목표 경로의 비용")],
                ["s", t("integration variable, a cost between c_min and c", "적분 변수. c_min과 c 사이의 비용이다")],
                ["n", t("dimension", "차원")],
            ]}/>
            <T
                en={<>
                    <p>
                        The integral
                        uses <InlineMath math="\int s\,(s^2 - c_{\min}^2)^{(n-1)/2} ds = (s^2 - c_{\min}^2)^{(n+1)/2}/(n+1)"/>.
                        In the example, <InlineMath math="c = 12"/> gives an expected next cost
                        of <InlineMath math="(2 \cdot 144 + 100)/36 = 10.78"/>. The derivative
                        of <InlineMath math="\mathbb E[f]"/> with respect
                        to <InlineMath math="c"/> at <InlineMath math="c_{\min}"/> is <InlineMath math="(n-1)/(n+1)"/>.
                        Close to the optimum, the gap therefore shrinks in expectation by this factor with
                        every sample: by a factor 1/3 in the plane and 5/7 in six dimensions. This linear
                        rate is the result of Gammell et al. (2014), and it holds only under the two
                        assumptions stated above.
                    </p>
                    <p>
                        <strong>When the ellipse does not help.</strong> The lower
                        bound <InlineMath math="f"/> ignores obstacles. In a maze the best path can be much
                        longer than <InlineMath math="c_{\min}"/>, and the ellipse then covers most of the
                        map even at the optimum. Informed RRT* behaves like RRT* in that case. The method
                        also does nothing before the first solution, so a hard feasibility problem stays
                        hard. Finally, the condition is about states and not about samples: with a small
                        step size, a sample outside the ellipse can still produce a new node inside it. The
                        paper notes that this matters only until the ellipse is filled with nodes to
                        within <InlineMath math="\eta"/> of its boundary.
                    </p>
                </>}
                ko={<>
                    <p>
                        적분에는 <InlineMath math="\int s\,(s^2 - c_{\min}^2)^{(n-1)/2} ds = (s^2 - c_{\min}^2)^{(n+1)/2}/(n+1)"/>을
                        쓴다. 위 예에서 <InlineMath math="c = 12"/>이면 다음 비용의
                        기댓값은 <InlineMath math="(2 \cdot 144 + 100)/36 = 10.78"/>이다. <InlineMath math="\mathbb E[f]"/>를 <InlineMath math="c"/>로
                        미분하면 <InlineMath math="c_{\min}"/>에서 <InlineMath math="(n-1)/(n+1)"/>이다. 따라서 최적
                        근처에서는 sample 하나마다 최적과의 차이가 평균적으로 이 비율로 줄어든다. 평면에서는 1/3배, 6차원에서는 5/7배다. 이 선형 수렴 속도는
                        Gammell et al.(2014)의 결과이며, 앞의 두 가정에서만 성립한다.
                    </p>
                    <p>
                        <strong>타원이 도움이 되지 않는 경우.</strong> 하한 <InlineMath math="f"/>는 장애물을 고려하지 않는다. 미로에서는
                        최적 경로도 <InlineMath math="c_{\min}"/>보다 훨씬 길 수 있고, 그러면 최적 비용에서도 타원이 맵의 대부분을 덮는다. 이때
                        Informed RRT*는 RRT*와 비슷하게 동작한다. 첫 해를 찾기 전에는 하는 일이 없으므로, 경로 하나를 찾기 어려운 문제는 여전히 어렵다.
                        또한 이 조건은 sample이 아니라 상태에 대한 것이다. step size가 작으면 타원 밖의 sample도 타원 안에 새 노드를 만들 수 있다.
                        논문은 타원이 경계에서 <InlineMath math="\eta"/> 이내까지 노드로 채워지기 전에만 이 점이 문제가 된다고 설명한다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox uses a wide map whose diagonal is partly blocked, so the
                    optimal path bends slightly off the straight line. Until the first path
                    appears, samples scatter across the whole map. After that they stay in a
                    diagonal band, which is the informed ellipse. The red Informed path ends
                    below the dashed RRT* path grown with the same seed and budget in most runs, because
                    RRT* keeps sampling the empty corners. Raise the budget or press regrow to
                    compare other runs.
                </p>}
                ko={<p>
                    sandbox는 대각선이 일부 막힌 넓은 맵이다. 그래서 최적 경로가 직선에서 살짝
                    꺾인다. 첫 경로가 나오기 전에는 sample이 맵 전체에 흩어진다. 경로가 나오면
                    sample이 대각선 띠 모양의 informed 타원 안에만 떨어진다. 빨간 Informed 경로는
                    같은 seed·예산으로 키운 점선 RRT* 경로보다 대체로 비용이 낮다. RRT*는 빈 구석에서도
                    계속 sample을 뽑기 때문이다. 예산을 올리거나 다시 키우기를 눌러 다른 경우도
                    비교할 수 있다.
                </p>}
            />
            <InformedRrtStarSandbox/>
            <TraceReplay algo="informed_rrt_star" maps={["open01", "maze01"]} label={t(
                "Traces from the repository's Informed RRT* demo. After the first solution the samples concentrate in the start–goal ellipse and the path improves in steps",
                "저장소 Informed RRT* demo의 trace. 첫 해 이후 sample이 start–goal 타원에 몰리고, 경로가 계단식으로 좋아진다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The planner file is the RRT* loop with a different sampling line.
                    Choose-parent, rewire, and the ellipse sampler{" "}
                    <code>informed_sample</code> live in the shared sampling module, and other
                    informed planners reuse them. This file only switches between uniform and
                    ellipse sampling, depending on whether a solution exists. The full source
                    follows.
                </p>}
                ko={<p>
                    planner 파일은 RRT* 루프에서 sampling 부분만 바꾼 것이다. choose-parent,
                    rewire, 타원 sampling 함수 <code>informed_sample</code>은 공유 sampling
                    모듈에 있고, 다른 informed planner들도 재사용한다. 이 파일은 해가 있는지에
                    따라 균일 sample과 타원 sample 중 하나를 고른다. 전체 코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/informed_rrt_star.py",
                            code: informedRrtStarPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/informed_rrt_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/informed_rrt_star.cpp",
                            code: informedRrtStarCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/informed_rrt_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete Informed RRT* implementation, embedded from the repository sources",
                    "Informed RRT* 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    J. D. Gammell, S. S. Srinivasa, T. D. Barfoot,{" "}
                    <a href="https://doi.org/10.1109/IROS.2014.6942976" target="_blank"
                       rel="noopener noreferrer">
                        <em>Informed RRT*: Optimal Sampling-based Path Planning Focused via
                        Direct Sampling of an Admissible Ellipsoidal Heuristic</em>
                    </a>,
                    IEEE/RSJ International Conference on Intelligent Robots and Systems
                    (IROS), 2014.
                </li>
                <li>
                    J. D. Gammell, T. D. Barfoot, S. S. Srinivasa,{" "}
                    <a href="https://doi.org/10.1109/TRO.2018.2830331" target="_blank"
                       rel="noopener noreferrer">
                        <em>Informed Sampling for Asymptotically Optimal Path Planning</em>
                    </a>,
                    IEEE Transactions on Robotics, 2018.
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

export default InformedRrtStar
