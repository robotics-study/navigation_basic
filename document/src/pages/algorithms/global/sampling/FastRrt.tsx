import {T, useTr} from "../../../../libs/i18n";
import Proof from "../../../../components/Proof";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import FastRrtSandbox from "../../../../components/panels/global/fast_rrt/FastRrtSandbox";
import fastRrtPy from "../../../../../../python/navigation/global_planning/sampling/fast_rrt.py?raw";
import fastRrtCpp from "../../../../../../cpp/src/global_planning/sampling/fast_rrt.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const FastRrt = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    RRT* converges to the optimum but wastes part of its budget. It keeps
                    sampling regions the tree already covers, and it discards the iteration
                    whenever the straight extension is blocked. Fast-RRT (Wu et al., 2021)
                    targets these losses. The version here keeps the RRT* tree with
                    choose-parent and rewire, and adds three changes. It samples mainly where
                    the tree has not reached. It tries random directions when an extension is
                    blocked. Once a feasible path exists, it shortens the path with the
                    triangle inequality.
                </p>}
                ko={<p>
                    RRT*는 최적으로 수렴하지만 예산의 일부를 낭비한다. 트리가 이미 덮은 영역에서
                    계속 sample을 뽑고, 직선 확장이 막히면 그 반복을 버린다. Fast-RRT(Wu et al.,
                    2021)는 이 낭비를 줄인다. 여기 구현은 RRT* 트리와 choose-parent, rewire를
                    그대로 두고 세 가지를 더한다. 트리가 아직 닿지 않은 곳 위주로 sample을 뽑는다.
                    확장이 막히면 무작위 방향을 시도한다. 실행 가능한 경로가 생기면 삼각
                    부등식으로 그 경로를 줄인다.
                </p>}
            />

            <h2>{t("Three Additions to RRT*", "RRT*에 더한 세 가지 기법")}</h2>
            <T
                en={<>
                    <p>
                        The base of the version here is RRT*: sample, steer toward the sample from the nearest
                        node, choose the cheapest feasible parent in the neighborhood, and
                        rewire neighbors that get cheaper through the new node. Three
                        changes are added to it.
                    </p>
                    <p>
                        <strong>Fast-Sampling.</strong> A free draw is rejected while it
                        lands within a threshold distance of any existing node, so samples
                        concentrate on the unexplored area:
                    </p>
                    <BlockMath math="\text{accept } q \iff q = \text{goal (biased draw)} \;\;\text{or}\;\; \min_{v \in \text{tree}} \lVert q - v \rVert > r"/>
                    <Terms items={[
                        ["q", "the candidate random sample being tested for acceptance"],
                        ["v", "a node already in the search tree"],
                        ["\\lVert q - v \\rVert", "Euclidean distance from the sample to that node"],
                        ["r", <><strong>the new term</strong>: the threshold. A free sample within this distance of any node is deemed already explored and redrawn (up to a bounded number of retries)</>],
                        ["\\text{goal (biased draw)}", <>with probability <InlineMath math="p"/> the sample is the goal itself, and that draw is always accepted so the tree can still reach the goal</>],
                    ]}/>
                    <p>
                        <strong>Random Steering.</strong> When the straight step toward the
                        sample is blocked, the iteration is not discarded. Random directions
                        are tried, and the first collision-free one is taken:
                    </p>
                    <BlockMath math="q_{\text{new}} = q_{\text{near}} + \eta\,(\cos\theta,\ \sin\theta), \qquad \theta \sim \mathrm{Uniform}(0, 2\pi)"/>
                    <Terms items={[
                        ["q_{\\text{new}}", "the candidate new node produced by a random direction"],
                        ["q_{\\text{near}}", <>the tree node nearest to the sample, from which the extension is attempted</>],
                        ["\\eta", "the step size: the fixed extension distance of one steer"],
                        ["\\theta", <><strong>the new term</strong>: a random heading drawn uniformly in <InlineMath math="[0, 2\pi)"/>, retried up to a bounded count until the step is collision-free</>],
                    ]}/>
                    <p>
                        <strong>Fast-Optimal.</strong> Once a node reaches the goal region,
                        the extracted path is shortcut by the triangle inequality: from each
                        kept waypoint, jump to the farthest later waypoint still reachable by
                        a collision-free straight segment. The cheapest shortened path so far
                        is kept, and it can improve at any time as in RRT*.
                    </p>
                </>}
                ko={<>
                    <p>
                        여기 구현의 기본은 RRT*다. sample을 뽑고, nearest 노드에서 sample 쪽으로 steer하고,
                        neighborhood에서 가장 싼 실행 가능한 부모를 고르고, 새 노드를 거쳐 싸지는
                        이웃을 rewire한다. 여기에 세 가지를 더한다.
                    </p>
                    <p>
                        <strong>Fast-Sampling.</strong> goal bias로 뽑힌 것이 아닌 sample은
                        기존 노드에서 threshold 거리 안에 떨어지면 거부하고 다시 뽑는다. 그래서
                        sample이 트리가 아직 닿지 않은 공간에 몰린다.
                    </p>
                    <BlockMath math="\text{accept } q \iff q = \text{goal (biased draw)} \;\;\text{or}\;\; \min_{v \in \text{tree}} \lVert q - v \rVert > r"/>
                    <Terms items={[
                        ["q", "받아들일지 검사 중인 후보 무작위 sample"],
                        ["v", "이미 탐색 트리에 있는 노드"],
                        ["\\lVert q - v \\rVert", "sample에서 그 노드까지의 유클리드 거리"],
                        ["r", <><strong>새로 추가된 항</strong>: threshold 거리. 어느 노드로부터든 이 거리 안에 든 sample은 이미 탐사한 곳으로 보고 다시 뽑는다 (재시도 횟수에는 상한이 있다)</>],
                        ["\\text{goal (biased draw)}", <>확률 <InlineMath math="p"/>로 goal 자체를 sample로 쓴다. 트리가 goal에 닿을 수 있도록 이 sample은 항상 받아들인다</>],
                    ]}/>
                    <p>
                        <strong>Random Steering.</strong> sample 쪽 직선 스텝이 막혀도 반복을
                        버리지 않는다. 무작위 방향을 차례로 시도해 충돌이 없는 첫 방향을
                        취한다.
                    </p>
                    <BlockMath math="q_{\text{new}} = q_{\text{near}} + \eta\,(\cos\theta,\ \sin\theta), \qquad \theta \sim \mathrm{Uniform}(0, 2\pi)"/>
                    <Terms items={[
                        ["q_{\\text{new}}", "무작위 방향으로 만든 새 노드 후보"],
                        ["q_{\\text{near}}", <>sample에 가장 가까운 트리 노드. 확장을 시도하는 출발점이다</>],
                        ["\\eta", "step size. steer 한 번의 고정 확장 거리"],
                        ["\\theta", <><strong>새로 추가된 항</strong>: <InlineMath math="[0, 2\pi)"/>에서 균일하게 뽑는 무작위 방향. 충돌 없는 스텝이 나올 때까지 정해진 횟수만큼 다시 뽑는다</>],
                    ]}/>
                    <p>
                        <strong>Fast-Optimal.</strong> 노드가 goal 영역에 닿으면 추출한 경로를
                        삼각 부등식으로 줄인다. 남기기로 한 waypoint마다, 충돌 없는 직선으로
                        갈 수 있는 가장 먼 뒤쪽 waypoint로 건너뛴다. 이렇게 줄인 경로 중 가장
                        싼 것을 유지하고, RRT*처럼 anytime으로 개선한다.
                    </p>
                </>}
            />
            <h3>{t("What the retries achieve", "재시도의 효과")}</h3>
            <T
                en={<p>
                    Let <InlineMath math="\varphi"/> be the fraction of the free space
                    within <InlineMath math="r"/> of the tree, and let <InlineMath math="\rho"/> be the
                    fraction of directions in which a step of
                    length <InlineMath math="\eta"/> from <InlineMath math="q_{\text{near}}"/> is free.
                    Draws are independent, so
                </p>}
                ko={<p>
                    free 공간 중 트리에서 <InlineMath math="r"/> 이내인
                    비율을 <InlineMath math="\varphi"/>, <InlineMath math="q_{\text{near}}"/>에서
                    길이 <InlineMath math="\eta"/>인 스텝에 충돌이 없는 방향의 비율을 <InlineMath math="\rho"/>라 하자. 뽑기는 서로
                    독립이므로 다음이 성립한다.
                </p>}
            />
            <BlockMath math={t(
                "\\mathbb{E}[\\#\\text{draws}] = \\sum_{k \\ge 1} k\\,\\varphi^{k-1}(1-\\varphi) = \\frac{1}{1-\\varphi}, \\qquad \\Pr[\\text{escape}] = 1 - (1-\\rho)^m",
                "\\mathbb{E}[\\text{뽑는 횟수}] = \\sum_{k \\ge 1} k\\,\\varphi^{k-1}(1-\\varphi) = \\frac{1}{1-\\varphi}, \\qquad \\Pr[\\text{탈출}] = 1 - (1-\\rho)^m",
            )}/>
            <Terms items={[
                [t("\\#\\text{draws}", "\\text{뽑는 횟수}"), t("number of samples drawn until one lies outside the explored region, when retries are not limited", "재시도에 제한이 없을 때, 탐사한 영역 밖의 sample이 나올 때까지 뽑는 횟수")],
                ["\\varphi", <T en={<><strong>new term</strong>: fraction of the free space already within r of a node</>} ko={<><strong>새로 추가된 항</strong>: free 공간 중 어떤 노드에서 r 이내인 비율</>}/>],
                [t("\\text{escape}", "\\text{탈출}"), t("event that at least one random direction is collision-free", "무작위 방향 중 하나 이상에 충돌이 없는 사건")],
                ["\\rho,\\ m", t("fraction of free directions, and number of random directions tried", "충돌 없는 방향의 비율과 시도하는 무작위 방향의 수")],
            ]}/>
            <T
                en={<p>
                    With <InlineMath math="\varphi = 0.8"/> an unlimited loop needs 5 draws on average, and
                    the number diverges as the tree fills the space. The loop here therefore stops after 10
                    rejections and takes the next draw as it is. The probability of 10 rejections
                    is <InlineMath math="0.8^{10} = 0.107"/> at <InlineMath math="\varphi = 0.8"/> and <InlineMath math="0.95^{10} = 0.599"/> at <InlineMath math="\varphi = 0.95"/>,
                    so sampling returns gradually to uniform. In a narrow spot
                    with <InlineMath math="\rho = 0.1"/>, one random direction succeeds with probability 0.1
                    and ten with probability <InlineMath math="1 - 0.9^{10} = 0.651"/>.
                </p>}
                ko={<p>
                    <InlineMath math="\varphi = 0.8"/>이면 제한 없는 루프는 평균 5번 뽑고, 트리가 공간을 채울수록 이 수는 발산한다. 그래서 여기
                    구현은 10번 거부하면 다음 sample을 그대로 쓴다. 10번 모두 거부될
                    확률은 <InlineMath math="\varphi = 0.8"/>에서 <InlineMath math="0.8^{10} = 0.107"/>, <InlineMath math="\varphi = 0.95"/>에서 <InlineMath math="0.95^{10} = 0.599"/>다.
                    따라서 sampling은 점차 균일 분포로 돌아간다. <InlineMath math="\rho = 0.1"/>인 좁은 곳에서 무작위 방향 하나가 성공할 확률은
                    0.1이고, 열 개를 시도하면 <InlineMath math="1 - 0.9^{10} = 0.651"/>이다.
                </p>}
            />
            <h3>{t("A shortcut by hand", "손으로 계산하는 shortcut")}</h3>
            <T
                en={<p>
                    Take the path <InlineMath math="(0,0), (0.5,1), (1.5,1.2), (2.5,1), (3,0)"/> of length
                    4.276 and the obstacle <InlineMath math="[1.3,1.7] \times [-0.5,0.3]"/>. The test begins
                    at the first waypoint with the farthest target. The
                    segment <InlineMath math="(0,0) \to (3,0)"/> hits the obstacle. The
                    segment <InlineMath math="(0,0) \to (2.5,1)"/> passes the obstacle at height 0.52 and is
                    free, so two waypoints are dropped. Only <InlineMath math="(3,0)"/> remains after that.
                    The result <InlineMath math="(0,0), (2.5,1), (3,0)"/> has
                    length <InlineMath math="2.693 + 1.118 = 3.811"/>. The shortest collision-free path goes
                    over the two upper corners of the obstacle and has
                    length <InlineMath math="2\sqrt{1.3^2 + 0.3^2} + 0.4 = 3.068"/>. A shortcut cannot reach
                    it, because it deletes waypoints and never moves them.
                </p>}
                ko={<p>
                    길이가 4.276인 경로 <InlineMath math="(0,0), (0.5,1), (1.5,1.2), (2.5,1), (3,0)"/>과
                    장애물 <InlineMath math="[1.3,1.7] \times [-0.5,0.3]"/>을 생각한다. 첫 waypoint에서 가장 먼 점부터 검사한다.
                    선분 <InlineMath math="(0,0) \to (3,0)"/>은 장애물에 부딪힌다.
                    선분 <InlineMath math="(0,0) \to (2.5,1)"/>은 높이 0.52 이상에서 장애물 위를 지나므로 충돌이 없고, waypoint 두
                    개가 빠진다. 그 뒤에는 <InlineMath math="(3,0)"/>만 남는다.
                    결과 <InlineMath math="(0,0), (2.5,1), (3,0)"/>의
                    길이는 <InlineMath math="2.693 + 1.118 = 3.811"/>이다. 충돌 없는 최단 경로는 장애물의 위쪽 두 모서리를 지나고
                    길이는 <InlineMath math="2\sqrt{1.3^2 + 0.3^2} + 0.4 = 3.068"/>이다. shortcut은 waypoint를 지우기만
                    하고 옮기지 않으므로 이 경로에 도달할 수 없다.
                </p>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>No new optimality proof</strong>: the three additions change{" "}
                        <em>where</em> and <em>how fast</em> the tree explores. The paper calls Fast-Optimal
                        asymptotically optimal without a proof. The version here keeps the choose-parent and
                        rewire steps of RRT*, but the optimality proof of RRT* assumes independent uniform
                        samples, and Fast-Sampling makes each sample depend on the current tree. No proof
                        for the combination is given here.</li>
                    <li><strong>Difference from the paper</strong>: Wu et al. run a plain RRT with
                    Fast-Sampling and Random Steering, called Improved-RRT, several times from scratch.
                    Their Fast-Optimal <em>fuses the resulting paths</em> where they come within a threshold
                    of each other, and then fine-tunes the result with straight segments. The fusion is not
                    implemented here. This repository keeps one persistent RRT* tree and shortens a single
                    path instead. The paper resamples without a limit and tries one random direction per
                    blocked extension, while the code here allows up to 10 of each. The paper describes no
                    goal bias, and the code here uses 0.05.</li>
                    <li><strong>Anytime</strong>: the cheapest shortened path seen so far is
                        kept, so the result only improves. The loop always runs its full
                        budget.</li>
                    <li><strong>Probabilistically complete</strong>, like RRT. The proof on the RRT page
                    only needs the next ball of the chain to be sampled with a probability that stays above
                    a positive constant. A region outside the explored area is hit at least as often as
                    under uniform sampling. A region inside it is hit whenever 10 rejections are followed by
                    a hit, with a probability of at least <InlineMath math="\varphi_0^{10}"/> times the
                    uniform one, where <InlineMath math="\varphi_0 > 0"/> is the explored fraction of the
                    start node alone. Without the cap this probability would be zero.</li>
                    <li><strong>Shortcuts never lengthen the path</strong>: replacing a
                        subpath by a straight segment cannot make it longer (proof below).</li>
                    <li><strong>Cost</strong>: each iteration has RRT*'s nearest query,
                        near-set scan, and up to <InlineMath math="|N|"/> collision checks for
                        each of choose-parent and rewire. Added to that are the Fast-Sampling
                        rejection loop and, when blocked, the Random Steering attempts. Both
                        are bounded by the retry cap.</li>
                    <li><strong>Goal handling</strong>: the goal never enters the tree, so it
                        is never a nearest, near, or rewire candidate. Only the best path and
                        its cost are tracked.</li>
                </ul>}
                ko={<ul>
                    <li><strong>새로운 최적성 증명은 없다</strong>: 세 가지 변경은 트리가{" "}
                        <em>어디를</em>, <em>얼마나 빨리</em> 탐색하는지만 바꾼다. 논문은 Fast-Optimal을 asymptotically optimal하다고 부르지만 증명은 없다. 여기 구현은 RRT*의 choose-parent와 rewire를 그대로 쓴다.
그러나 RRT*의 최적성 증명은 독립이고 균일한 sample을 가정하는데, Fast-Sampling에서는 sample이 현재 트리에 의존한다. 둘을 합친 경우의 증명은 여기서 다루지
않는다.</li>
                    <li><strong>논문과 다른 점</strong>: Wu et al.은 plain RRT에 Fast-Sampling과 Random Steering을 더한
                    Improved-RRT를 여러 번 새로 실행한다. Fast-Optimal은 이렇게 얻은 <em>경로들이 threshold 안으로 가까워지는 곳에서 이들을
                    합치고</em>, 결과를 직선 구간으로 다듬는다. 경로를 합치는 단계는 이 저장소에 구현되어 있지 않다. 이 저장소는 RRT* 트리 하나를 유지하고 단일
                    경로를 줄인다. 또 논문은 제한 없이 다시 뽑고 막힌 확장마다 무작위 방향을 하나만 시도하지만, 여기 코드는 각각 10번까지 시도한다. 논문에는 goal
                    bias에 대한 설명이 없고, 여기 코드는 0.05를 쓴다.</li>
                    <li><strong>Anytime</strong>: 지금까지 본 가장 싼 경로를 유지하므로 결과는
                        좋아지기만 한다. 루프는 항상 예산을 다 쓴다.</li>
                    <li>RRT처럼 <strong>probabilistically complete</strong>하다. RRT 페이지의 증명에 필요한 것은 다음 공이 뽑힐
                    확률이 양의 상수 이상이라는 조건뿐이다. 탐사한 영역 밖은 균일 sampling 이상의 확률로 뽑힌다. 탐사한 영역 안은 10번 거부된 다음에 뽑힐 수 있고,
                    그 확률은 균일 sampling의 <InlineMath math="\varphi_0^{10}"/>배
                    이상이다. <InlineMath math="\varphi_0 > 0"/>는 시작 노드 하나가 덮는 비율이다. 상한이 없으면 이 확률은 0이 된다.</li>
                    <li><strong>shortcut은 경로를 늘리지 않는다</strong>: 부분 경로를 직선으로
                        바꾸면 길이가 늘지 않는다 (아래 증명).</li>
                    <li><strong>비용</strong>: 반복마다 RRT*의 nearest query와 near 집합 스캔이
                        든다. choose-parent와 rewire의 collision checking은 각각 최대{" "}
                        <InlineMath math="|N|"/>회다. 여기에 Fast-Sampling의 거부 루프가
                        더해지고, 확장이 막히면 Random Steering 시도도 더해진다. 둘 다 재시도
                        상한을 넘지 않는다.</li>
                    <li><strong>goal 처리</strong>: goal은 트리에 넣지 않으므로
                        nearest·near·rewire 후보가 되지 않는다. 최선 경로와 그 비용만
                        추적한다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The RRT* loop with sampling and extension replaced by the Fast-RRT
                    versions, and with a shortcut step after the goal test:
                </p>}
                ko={<p>
                    RRT* 루프에서 sampling과 확장을 Fast-RRT 방식으로 바꾸고, goal 검사 뒤에
                    shortcut 단계를 붙인다:
                </p>}
            />
            <Pseudocode code={`tree ← {start};  best ← ∞
repeat max_iterations times:
    q_rand ← goal w.p. p, else resample until farther than r from every node   # 1
    q_new  ← steer(nearest(q_rand), q_rand, η)                                 # 2
    if q_new blocked: q_new ← first collision-free random probe from q_near    # 3
    if still blocked: continue
    N ← tree nodes within near radius of q_new
    parent ← argmin over feasible v ∈ N of cost(v) + ‖v−q_new‖;  add q_new     # 4
    for u ∈ N: if routing through q_new is cheaper, re-parent u;  propagate    # 5
    if q_new reaches goal region:                                             # 6
        path ← shortcut(path_to(q_new) + goal)                                # 7
        if cost(path) < best: best ← cost(path);  publish path`}/>
            <T
                en={<ol>
                    <li>Fast-Sampling: the goal bias stays, but any other sample is redrawn
                        while it lies within <InlineMath math="r"/> of a
                        node, up to a fixed number of retries. The tree spends less effort on
                        regions it already covers.</li>
                    <li>The ordinary steer toward the sample from the nearest node.</li>
                    <li>Random Steering runs only if the straight step is blocked. It tries
                        fixed-length steps in random directions until one is collision-free.
                        This helps the tree get through narrow gaps where straight extensions
                        keep colliding.</li>
                    <li>Choose-parent is the same as in RRT*. A farther neighbor may offer a
                        cheaper route than the nearest node.</li>
                    <li>Rewire is the same as in RRT*. A neighbor that gets cheaper through
                        the new node is re-parented, and the saving must propagate to its
                        whole subtree to keep the costs correct.</li>
                    <li>There is no early return. Reaching the goal only updates the best
                        path, and the loop keeps improving until the budget runs out.</li>
                    <li>Fast-Optimal: shorten the extracted path and keep it only if it beats
                        the best cost so far. The shortcut greedily jumps to the farthest
                        reachable waypoint in a single pass.</li>
                </ol>}
                ko={<ol>
                    <li>Fast-Sampling: goal bias는 그대로 둔다. 나머지 sample은 어느 노드로부터든{" "}
                        <InlineMath math="r"/> 안에 있으면 정해진 횟수까지
                        다시 뽑는다. 이미 덮은 영역을 다시 탐색하는 일이 줄어든다.</li>
                    <li>nearest 노드에서 sample 쪽으로 뻗는 평범한 steer다.</li>
                    <li>Random Steering은 직선 스텝이 막혔을 때만 한다. 충돌 없는 스텝이 나올
                        때까지 무작위 방향으로 고정 길이 스텝을 시도한다. 직선 확장이 계속
                        부딪히는 좁은 gap을 지나는 데 도움이 된다.</li>
                    <li>choose-parent는 RRT*와 같다. nearest 노드보다 더 먼 이웃을 거치는
                        길이 더 쌀 수 있다.</li>
                    <li>rewire도 RRT*와 같다. 새 노드를 거쳐 싸지는 이웃은 부모를 바꾼다.
                        줄어든 비용은 부분 트리 전체에 전파해야 비용이 정확하게
                        유지된다.</li>
                    <li>조기 반환이 없다. goal에 닿으면 최선 경로만 갱신하고, 예산이 끝날
                        때까지 계속 개선한다.</li>
                    <li>Fast-Optimal: 추출한 경로를 줄인 뒤, 지금까지의 최선 비용보다 쌀 때만
                        채택한다. 갈 수 있는 가장 먼 waypoint로 greedy하게 건너뛰며 한 번만
                        훑는다.</li>
                </ol>}
            />
            <Proof title={t("Why the shortcut never makes a path worse", "shortcut이 경로를 더 나쁘게 만들지 않는 이유")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> A shortcut replaces a run of waypoints{" "}
                            <InlineMath math="p_i, p_{i+1}, \dots, p_j"/> with the single
                            straight chord <InlineMath math="p_i \to p_j"/>, and it does so
                            only when that chord is collision-free. Its length compares to the
                            polyline it removes by the triangle inequality, applied along the
                            run:
                        </p>
                        <BlockMath math="\lVert p_i - p_j \rVert \;\le\; \sum_{k=i}^{j-1} \lVert p_k - p_{k+1} \rVert"/>
                        <Terms items={[
                            ["p_i,\\ p_j", "the kept endpoints of the shortcut: the waypoint jumped from and the farthest later waypoint still reachable by a straight collision-free segment"],
                            ["p_k, p_{k+1}", <>consecutive waypoints of the original polyline between <InlineMath math="p_i"/> and <InlineMath math="p_j"/></>],
                            ["\\lVert p_i - p_j \\rVert", "length of the replacement chord"],
                            ["\\sum_{k=i}^{j-1} \\lVert p_k - p_{k+1}\\rVert", "total length of the original subpath being replaced"],
                        ]}/>
                        <p>
                            Each greedy pass replaces disjoint runs. Summing the inequality over
                            them shows that the total length after is{" "}
                            <InlineMath math="\le"/> the total length before. So a shortcut never
                            makes the path longer, and the best path is replaced only by a
                            strictly cheaper one. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> shortcut은 연속한 waypoint{" "}
                            <InlineMath math="p_i, p_{i+1}, \dots, p_j"/>를 하나의 직선{" "}
                            <InlineMath math="p_i \to p_j"/>로 바꾼다. 이 직선에 충돌이 없을 때만
                            바꾼다. 구간을 따라 삼각 부등식을 적용하면 없어지는 polyline과
                            길이를 비교할 수 있다.
                        </p>
                        <BlockMath math="\lVert p_i - p_j \rVert \;\le\; \sum_{k=i}^{j-1} \lVert p_k - p_{k+1} \rVert"/>
                        <Terms items={[
                            ["p_i,\\ p_j", "shortcut의 양 끝점. 건너뛰기를 시작하는 waypoint와, 충돌 없는 직선으로 갈 수 있는 가장 먼 뒤쪽 waypoint"],
                            ["p_k, p_{k+1}", <><InlineMath math="p_i"/>와 <InlineMath math="p_j"/> 사이 원래 polyline의 연속한 waypoint</>],
                            ["\\lVert p_i - p_j \\rVert", "새로 놓는 직선의 길이"],
                            ["\\sum_{k=i}^{j-1} \\lVert p_k - p_{k+1}\\rVert", "대체되는 원래 부분 경로의 총 길이"],
                        ]}/>
                        <p>
                            greedy pass는 서로 겹치지 않는 구간들을 바꾼다. 구간마다 성립하는
                            부등식을 더하면, 바꾼 뒤의 총 길이는 바꾸기 전의 총 길이를 넘지
                            않는다. 따라서 shortcut은 경로를 더
                            길게 만들지 않는다. 최선 경로는 더 싼 경로가 나왔을 때만 바뀐다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <T
                en={<p>
                    The greedy pass is not optimal even among the paths that use a subset of the waypoints.
                    A long first jump can end at a waypoint with no good continuation, while a shorter jump
                    would have allowed a longer one afterwards. Testing all pairs of waypoints and running
                    Dijkstra on the result finds the best subset with <InlineMath math="O(k^2)"/> collision
                    checks for <InlineMath math="k"/> waypoints. The greedy pass has the same worst case and
                    usually stops earlier.
                </p>}
                ko={<p>
                    greedy pass는 waypoint의 부분집합으로 만들 수 있는 경로 중에서도 최적이 아닐 수 있다. 첫 점프를 길게 하면 이어 갈 좋은 선분이 없는
                    waypoint에 도착할 수 있고, 짧게 점프했다면 그다음에 더 길게 갈 수 있는 경우가 있다. waypoint의 모든 쌍을 검사하고 그 결과에
                    Dijkstra를 적용하면 가장 좋은 부분집합을 찾는다. waypoint가 <InlineMath math="k"/>개면 collision
                    checking은 <InlineMath math="O(k^2)"/>번이다. greedy pass도 최악의 경우는 같지만 보통 더 일찍 끝난다.
                </p>}
            />

            <h2>{t("Reported and Measured Results", "논문의 결과와 측정 결과")}</h2>
            <T
                en={<>
                    <p>
                        Wu et al. (2021) test in MATLAB on 2D maps of 1200 × 900 with 100 runs per setting.
                        They report the following:
                    </p>
                    <ul>
                        <li>Improved-RRT needs 0.016 s where RRT needs 0.043 s (first environment, step size
                        50), with 20.9% of the variance of the search time.</li>
                        <li>In maps with narrow passages, Improved-RRT takes about 15 to 17% of the time of
                        RRT.</li>
                        <li>Fast-RRT finds a near-optimal path about 20 times faster than RRT*. In the first
                        environment, a path within 5% of the optimum takes 0.322 s against 13.34 s.</li>
                    </ul>
                    <p>
                        These are measurements on the authors&apos; maps and code. The values of the two
                        thresholds are not listed, so the experiment cannot be repeated exactly, and the
                        numbers do not describe the variant in this repository. For that variant, the table
                        gives 800 iterations on the sandbox map below, with seeds 1 to 20.
                    </p>
                </>}
                ko={<>
                    <p>
                        Wu et al.(2021)은 1200 × 900 크기의 2D 맵에서 MATLAB으로 조건마다 100번 실행하고 다음 결과를 보고한다.
                    </p>
                    <ul>
                        <li>RRT가 0.043초 걸리는 문제를 Improved-RRT는 0.016초에 푼다(첫 번째 환경, step size 50). 탐색 시간의 분산은
                        RRT의 20.9%다.</li>
                        <li>좁은 통로가 있는 맵에서 Improved-RRT의 시간은 RRT의 약 15–17%다.</li>
                        <li>Fast-RRT는 near-optimal 경로를 RRT*보다 약 20배 빨리 찾는다. 첫 번째 환경에서 최적의 5% 이내 경로를 얻는 데
                        0.322초가 걸리고 RRT*는 13.34초가 걸린다.</li>
                    </ul>
                    <p>
                        이 값은 저자들의 맵과 코드에서 측정한 것이다. 두 threshold의 값이 논문에 없어 실험을 그대로 재현할 수 없고, 이 저장소의 변형에 해당하는
                        값도 아니다. 이 변형을 아래 sandbox 맵에서 800번 반복, seed 1–20으로 실행한 결과는 다음과 같다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("Planner", "Planner")}</th><th>{t("Successes", "성공")}</th><th>{t("Cost (mean of successes)", "비용 (성공한 실행의 평균)")}</th></tr>
                </thead>
                <tbody>
                <tr><td>RRT</td><td>14 / 20</td><td>36.72</td></tr>
                <tr><td>RRT*</td><td>14 / 20</td><td>31.08</td></tr>
                <tr><td>{t("Fast-RRT, 1 attempt", "Fast-RRT, 시도 1번")}</td><td>19 / 20</td><td>29.38</td></tr>
                <tr><td>{t("Fast-RRT, 10 attempts", "Fast-RRT, 시도 10번")}</td><td>19 / 20</td><td>28.93</td></tr>
                </tbody>
            </table>
            <T
                en={<p>
                    One attempt already gives the same success count here, so the larger cap matters little
                    on this map. The threshold <InlineMath math="r"/> should stay below the step size and
                    below the width of the narrowest passage of interest. If the balls of
                    radius <InlineMath math="r"/> around nodes at the mouth of a passage cover its interior,
                    samples there are rejected and the tree is steered away from the passage it has to
                    enter. Fast-Sampling also needs the distance to the nearest node for every draw, which
                    in this code is a scan over the whole tree.
                </p>}
                ko={<p>
                    이 맵에서는 한 번만 시도해도 성공 횟수가 같으므로 상한을 늘린 효과가 작다. threshold <InlineMath math="r"/>은 step
                    size보다, 그리고 지나야 할 가장 좁은 통로의 폭보다 작아야 한다. 통로 입구에 있는 노드의 반지름 <InlineMath math="r"/>인 공이 통로
                    안을 덮으면 그 안의 sample이 거부되고, 트리는 들어가야 할 통로에서 멀어진다. Fast-Sampling은 뽑을 때마다 가장 가까운 노드까지의 거리도
                    필요하다. 이 코드에서는 트리 전체를 훑는다.
                </p>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox has a vertical wall with a single-cell gap. Start and goal sit
                    at the same height near the bottom, and the gap is near the top, so the path
                    has to go up, through the gap, and back down. Fast-Sampling spreads the tree
                    evenly and Random Steering helps it through the gap. The red Fast-RRT path is
                    smoother and gets through more often than the dashed RRT path with the same
                    seed. Press regrow to compare other seeds. The replay below is the
                    repository demo on the benchmark maps.
                </p>}
                ko={<p>
                    sandbox는 한 칸짜리 gap만 남긴 세로 벽이 있는 맵이다. start와 goal은 아래쪽
                    같은 높이에 있고 gap은 위쪽에 있다. 그래서 경로가 위로 올라가 gap을 지나 다시
                    내려와야 한다. Fast-Sampling은 트리를 고르게 펴고, Random Steering은 gap을
                    지나는 것을 돕는다. 빨간 Fast-RRT 경로는 같은 seed의 점선 RRT 경로보다
                    매끈하고, 통로를 지나는 데 더 자주 성공한다. 다시 키우기 버튼으로 seed를 바꿔
                    비교할 수 있다. 아래 replay는 벤치마크 맵에서 돌린 저장소 demo다.
                </p>}
            />
            <FastRrtSandbox/>
            <TraceReplay algo="fast_rrt" maps={["maze01", "open01"]} label={t(
                "Traces from the repository's Fast-RRT demo. Fast-Sampling keeps the tree spreading into the unexplored area, and every path shown has already been shortened",
                "저장소 Fast-RRT demo의 trace. Fast-Sampling이 트리를 미탐사 공간으로 계속 펴 나간다. 표시되는 경로는 이미 shortcut으로 줄인 것이다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The RRT* tree, choose-parent, and rewire come from the shared sampling
                    module. The Fast-RRT file adds Fast-Sampling, Random Steering, and the
                    greedy shortcut. The full source follows.
                </p>}
                ko={<p>
                    RRT* 트리와 choose-parent, rewire는 공유 sampling 모듈에 있다. Fast-RRT
                    파일은 여기에 Fast-Sampling, Random Steering, greedy shortcut을 더한다. 전체
                    코드는 아래에 있다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/sampling/fast_rrt.py",
                            code: fastRrtPy,
                            href: `${REPO}/python/navigation/global_planning/sampling/fast_rrt.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/sampling/fast_rrt.cpp",
                            code: fastRrtCpp,
                            href: `${REPO}/cpp/src/global_planning/sampling/fast_rrt.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete Fast-RRT implementation, embedded from the repository sources",
                    "Fast-RRT 전체 구현. 저장소 소스를 그대로 embed 한 것이다",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    Z. Wu, Z. Meng, W. Zhao, Z. Wu,{" "}
                    <a href="https://doi.org/10.3390/app112411777" target="_blank"
                       rel="noopener noreferrer">
                        <em>Fast-RRT: A RRT-Based Optimal Path Finding Method</em>
                    </a>,
                    Applied Sciences, 11(24):11777, 2021.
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

export default FastRrt
