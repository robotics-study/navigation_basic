import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import InformedRrtStarSandbox from "../../../../components/panels/global/informed_rrt_star/InformedRrtStarSandbox";
import informedRrtStarPy from "../../../../../../python/navigation/global_planning/sampling/informed_rrt_star.py?raw";
import informedRrtStarCpp from "../../../../../../cpp/src/global_planning/sampling/informed_rrt_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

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

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Same guarantees as RRT*</strong>: asymptotically optimal and
                        probabilistically complete. The informed subset always contains the
                        optimal path, so restricting samples to it does not affect the
                        convergence argument.</li>
                    <li><strong>Faster convergence</strong>: after the first solution every
                        sample falls inside the shrinking ellipse, so the cost improves in far
                        fewer iterations. The effect is largest on wide, open maps where the
                        ellipse covers a small fraction of the free area.</li>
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
                    <li><strong>RRT*와 같은 보장</strong>: asymptotically optimal이고 probabilistically complete다.
                        informed subset은 항상 최적 경로를 포함하므로, sample을 그 안으로 제한해도
                        수렴 논증은 그대로 성립한다.</li>
                    <li><strong>더 빠른 수렴</strong>: 첫 해 이후의 sample은 모두 점점 줄어드는
                        타원 안에 떨어진다. 그래서 훨씬 적은 반복으로 비용이 내려간다. 타원이
                        free 공간의 작은 일부에 그치는 넓은 맵에서 효과가 가장 크다.</li>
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
            <Proof title={t("Why samples outside the ellipse cannot help", "타원 밖의 sample이 도움이 되지 않는 이유")}>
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

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox uses a wide map whose diagonal is partly blocked, so the
                    optimal path bends slightly off the straight line. Until the first path
                    appears, samples scatter across the whole map. After that they stay in a
                    diagonal band, which is the informed ellipse. The red Informed path ends
                    below the dashed RRT* path grown with the same seed and budget, because
                    RRT* keeps sampling the empty corners. Raise the budget or press regrow to
                    compare other runs.
                </p>}
                ko={<p>
                    sandbox는 대각선이 일부 막힌 넓은 맵이다. 그래서 최적 경로가 직선에서 살짝
                    꺾인다. 첫 경로가 나오기 전에는 sample이 맵 전체에 흩어진다. 경로가 나오면
                    sample이 대각선 띠 모양의 informed 타원 안에만 떨어진다. 빨간 Informed 경로는
                    같은 seed·예산으로 키운 점선 RRT* 경로보다 비용이 낮다. RRT*는 빈 구석에서도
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
