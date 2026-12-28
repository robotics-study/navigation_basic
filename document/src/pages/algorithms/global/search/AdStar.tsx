import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Proof from "../../../../components/Proof";
import ExampleGrid from "../../../../components/panels/global/ExampleGrid";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import AdStarSandbox from "../../../../components/panels/global/ad_star/AdStarSandbox";
import FamilyMap from "../../../../components/panels/global/ad_star/FamilyMap";
import adPy from "../../../../../../python/navigation/global_planning/search/ad_star.py?raw";
import adCpp from "../../../../../../cpp/src/global_planning/search/ad_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const AdStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The last two pages solved two different problems. D* Lite repairs its plan when
                    the map turns out to be wrong, and ARA* returns a usable path early and then
                    improves it. A robot driving through an unknown building often needs both,
                    because its control loop has to have a plan every cycle. AD* (Likhachev,
                    Ferguson, Gordon, Stentz &amp; Thrun, 2005) combines the two.
                </p>}
                ko={<p>
                    앞의 두 페이지는 서로 다른 문제를 풀었다. D* Lite는 지도가 틀렸을 때 계획을
                    repair하고, ARA*는 쓸 만한 경로를 먼저 내놓고 개선한다. 모르는 건물을 주행하는
                    로봇에게는 둘 다 필요할 때가 많다. 제어 루프가 매 주기마다 따라갈 계획을
                    요구하기 때문이다. AD*(Likhachev, Ferguson, Gordon, Stentz &amp; Thrun,
                    2005)는 이 둘을 결합한 알고리즘이다.
                </p>}
            />

            <h2>{t("Anytime and Incremental Search Combined", "anytime 탐색과 incremental 탐색의 결합")}</h2>
            <T
                en={<>
                    <p>
                        The problem combines those of the two preceding pages. A robot moves on a
                        graph towards a fixed goal. Some edge costs are unknown at first and change
                        when the robot's sensor reports an obstacle. At every moment the planner
                        should have a path from the robot's current position, together with a factor{" "}
                        <InlineMath math="\varepsilon"/> that bounds its cost relative to the best
                        path on the map as currently known. D* Lite provides no path until it has
                        restored optimality after a change. ARA* provides early paths, but its bound
                        is lost when an edge cost increases.
                    </p>
                </>}
                ko={<>
                    <p>
                        앞의 두 페이지에서 다룬 문제를 합친 것이다. 로봇이 그래프 위에서 고정된 목표를 향해 움직인다. 일부 edge 비용은 처음에 알 수
                        없고, 로봇의 센서가 장애물을 보고하면 바뀐다. planner는 매 순간 로봇의 현재 위치에서 출발하는 경로를 갖고 있어야 하고, 그
                        비용이 지금 알고 있는 지도의 최적 비용에 대해 갖는 비율의 상한 <InlineMath math="\varepsilon"/>도 알고
                        있어야 한다. D* Lite는 변화가 생긴 뒤 최적성을 회복할 때까지 경로를 내놓지 못한다. ARA*는 경로를 일찍 내놓지만 edge
                        비용이 오르면 한계가 보장되지 않는다.
                    </p>
                </>}
            />
            <FamilyMap/>
            <T
                en={<>
                    <p>
                        AD* takes D* Lite's backward, repairable search and adds two devices from
                        ARA*:
                    </p>
                    <ul>
                        <li><strong>ε-inflated keys, only for over-consistent vertices.</strong>{" "}
                            A vertex whose cost estimate <em>improved</em>{" "}
                            (<InlineMath math="g > rhs"/>) uses the inflated heuristic, which
                            produces a plan sooner. A vertex whose cost{" "}
                            <em>went up</em> (under-consistent, typically next to a newly
                            discovered wall) keeps an uninflated key. Cost increases have to
                            propagate in time for the <InlineMath math="\varepsilon"/>-bound to
                            hold.</li>
                        <li><strong>INCONS between passes.</strong> As in ARA*, a vertex that becomes
                            inconsistent after it was expanded waits for the next reopen, where the
                            keys of OPEN ∪ INCONS are recomputed under the current ε.</li>
                    </ul>
                    <p>
                        The implementation here lowers ε to 1 while the robot stands still, and the
                        robot steps only when the plan is optimal on the known map. When the
                        sensor finds a wall, ε is raised again to get a provisional plan quickly, and
                        then lowered as before.
                    </p>
                </>}
                ko={<>
                    <p>
                        AD*는 D* Lite의 backward repair 탐색에 ARA*의 장치 두 개를 더한 것이다:
                    </p>
                    <ul>
                        <li><strong>ε으로 inflated key를 over-consistent vertex에만 쓴다.</strong> 비용
                            추정이 <em>좋아진</em> vertex(<InlineMath math="g > rhs"/>)는 inflated
                            heuristic을 써서 계획을 빨리 얻는다. 비용이 <em>오른</em>{" "}
                            vertex(under-consistent, 보통 새로 발견된 벽 옆)는 inflate하지 않은 key를
                            쓴다. 비용 증가가 제때 전파되어야 <InlineMath math="\varepsilon"/>-한계가
                            유지되기 때문이다.</li>
                        <li><strong>패스 사이에 INCONS를 둔다.</strong> ARA*처럼, 확장된 뒤에 다시
                            inconsistent해진 vertex는 다음 reopen까지 기다린다. reopen할 때 OPEN ∪
                            INCONS의 key를 현재 ε으로 다시 계산한다.</li>
                    </ul>
                    <p>
                        여기 구현에서는 로봇이 멈춰 있는 동안 ε을 1까지 줄이고, 계획이 현재 알고 있는 지도에서 최적일 때만 한 걸음 움직인다. 센서가 벽을 발견하면 ε을 다시 올려 임시
                        계획을 빨리 얻은 뒤 같은 방식으로 줄여 간다.
                    </p>
                </>}
            />

            <h2>{t("Values and Keys", "상태값과 key")}</h2>
            <T
                en={<>
                    <p>
                        The search runs backward from the goal, as in D* Lite, so that the values
                        stay valid when the robot moves. Each vertex <InlineMath math="s"/> stores
                        an estimate <InlineMath math="g(s)"/> of its cost to the goal and a one-step
                        lookahead value computed from its successors:
                    </p>
                </>}
                ko={<>
                    <p>
                        D* Lite처럼 목표에서 거꾸로 탐색한다. 그래야 로봇이 움직여도 값을 계속 쓸 수 있다. 각 vertex{" "}
                        <InlineMath math="s"/>는 목표까지의 비용 추정치 <InlineMath math="g(s)"/>와, successor에서
                        한 단계 내다보고 계산한 값을 저장한다.
                    </p>
                </>}
            />
            <BlockMath math="\mathit{rhs}(s) \;=\; \begin{cases} 0 & s = \text{goal} \\ \displaystyle\min_{s' \in \mathrm{Succ}(s)} \bigl( c(s, s') + g(s') \bigr) & \text{otherwise} \end{cases}"/>
            <Terms items={[
                ["\\mathit{rhs}(s)", <T en={<>one-step lookahead value of the cost from <InlineMath math="s"/> to the goal</>} ko={<><InlineMath math="s"/>에서 목표까지의 비용을 한 단계 내다보고 계산한 값</>}/>],
                ["g(s)", <T en={<>stored cost-to-goal, set when <InlineMath math="s"/> is expanded</>} ko={<>저장된 목표까지의 비용. <InlineMath math="s"/>를 확장할 때 정해진다</>}/>],
                ["c(s, s')", <T en={<>edge cost on the currently known map, <InlineMath math="\infty"/> if the edge is blocked</>} ko={<>현재 알고 있는 지도의 edge 비용. 막혔으면 <InlineMath math="\infty"/>다</>}/>],
                ["\\mathrm{Succ}(s)", <T en={<>successors of <InlineMath math="s"/></>} ko={<><InlineMath math="s"/>의 successor 집합</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        A vertex with <InlineMath math="g = \mathit{rhs}"/> is consistent. If{" "}
                        <InlineMath math="g > \mathit{rhs}"/> it is <em>over-consistent</em>: a
                        cheaper route has been found and has to be passed on. If{" "}
                        <InlineMath math="g < \mathit{rhs}"/> it is <em>under-consistent</em>: the stored value relied on a route that has become more expensive. The correspondence with ARA* is that <InlineMath math="\mathit{rhs}"/> plays the role of ARA*'s <InlineMath math="g"/>, and <InlineMath math="g"/> the role of <InlineMath math="v"/>. ARA* on a static graph only ever meets over-consistent vertices.
                    </p>
                    <p>
                        LPA* and D* Lite order the queue by{" "}
                        <InlineMath math="[\min(g, \mathit{rhs}) + h;\ \min(g, \mathit{rhs})]"/>,
                        compared lexicographically. AD* inflates the heuristic in one of the two
                        cases only:
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="g = \mathit{rhs}"/>인 vertex는 consistent하다.{" "}
                        <InlineMath math="g > \mathit{rhs}"/>이면 <em>over-consistent</em>하다. 더 싼 길이
                        발견되었고 이를 이웃에 전달해야 한다.{" "}
                        <InlineMath math="g < \mathit{rhs}"/>이면 <em>under-consistent</em>하다. 저장된 값이 의존하던 길이 더 비싸졌다는 뜻이다. ARA*와 비교하면 <InlineMath math="\mathit{rhs}"/>가 ARA*의 <InlineMath math="g"/>에, <InlineMath math="g"/>가 <InlineMath math="v"/>에 해당한다. 그래프가 변하지 않는 ARA*에서는 over-consistent vertex만 나타난다.
                    </p>
                    <p>
                        LPA*와 D* Lite는 큐를{" "}
                        <InlineMath math="[\min(g, \mathit{rhs}) + h;\ \min(g, \mathit{rhs})]"/>의
                        사전식 순서로 정렬한다. AD*는 두 경우 중 하나에서만 heuristic을 inflate한다.
                    </p>
                </>}
            />
            <BlockMath math="\mathit{key}(s) \;=\; \begin{cases} \bigl[\, \mathit{rhs}(s) + \varepsilon\, h(s_{\text{robot}}, s);\;\; \mathit{rhs}(s) \,\bigr] & g(s) > \mathit{rhs}(s) \\[4pt] \bigl[\, g(s) + h(s_{\text{robot}}, s);\;\; g(s) \,\bigr] & g(s) \le \mathit{rhs}(s) \end{cases}"/>
            <Terms items={[
                ["\\mathit{key}(s)", <T en={<>priority of <InlineMath math="s"/>. The second component breaks ties in the first</>} ko={<><InlineMath math="s"/>의 우선순위. 첫 성분이 같으면 둘째 성분으로 정한다</>}/>],
                ["\\varepsilon", <T en={<><strong>new term:</strong> current inflation factor, applied to over-consistent vertices only</>} ko={<><strong>새로 추가된 항.</strong> 현재의 inflation factor. over-consistent vertex에만 적용한다</>}/>],
                ["h(s_{\\text{robot}}, s)", <T en={<>consistent estimate of the cost from the robot's position to <InlineMath math="s"/></>} ko={<>로봇의 위치에서 <InlineMath math="s"/>까지의 비용에 대한 consistent한 추정치</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The reason for the asymmetry is the direction of the error. An
                        over-consistent vertex holds a value that is too high, and delaying its
                        expansion only makes the published path longer than necessary, within the
                        bound <InlineMath math="\varepsilon"/>. An under-consistent vertex holds a
                        value that is too low. If its expansion is delayed too long, the search
                        stops with a cost that no real path attains. Its key therefore must not
                        exceed the key of any vertex whose value depends on it, and the proof below
                        shows that this requires the heuristic without inflation.
                    </p>
                    <p>
                        <strong>The offset <InlineMath math="k_m"/>.</strong> D* Lite adds an offset{" "}
                        <InlineMath math="k_m"/> to all new keys after the robot has moved, which
                        avoids recomputing the keys of the whole queue. The AD* pseudocode of 2005
                        has no such offset, and it recomputes all keys whenever{" "}
                        <InlineMath math="\varepsilon"/> changes. The implementation in this
                        repository carries <InlineMath math="k_m"/> over from its D* Lite code but
                        also rebuilds the queue after every change. All keys then contain the same
                        offset, and the order does not depend on it.
                    </p>
                </>}
                ko={<>
                    <p>
                        비대칭인 이유는 오차의 방향에 있다. over-consistent vertex의 값은 실제보다 크다. 확장이 늦어져도 발표하는 경로가
                        필요 이상으로 길어질 뿐이고, 그 정도는 <InlineMath math="\varepsilon"/> 이내다.
                        under-consistent vertex의 값은 실제보다 작다. 확장을 너무 미루면 어떤 실제 경로로도 얻을 수 없는 비용을 가지고
                        탐색이 끝난다. 그러므로 이 vertex의 key는 그 값에 의존하는 어떤 vertex의 key보다도 크면 안 된다. 아래 증명에서
                        보듯이 이 조건을 지키려면 heuristic을 inflate하지 않아야 한다.
                    </p>
                    <p>
                        <strong>offset <InlineMath math="k_m"/>.</strong> D* Lite는 로봇이 움직인 뒤 새로 계산하는
                        key에 offset <InlineMath math="k_m"/>을 더해, 큐 전체의 key를 다시 계산하지 않아도 되게 한다.
                        2005년 논문의 AD* pseudocode에는 이 offset이 없고, <InlineMath math="\varepsilon"/>이
                        바뀔 때마다 모든 key를 다시 계산한다. 이 저장소의 구현은 D* Lite 코드의 <InlineMath math="k_m"/>을 그대로
                        두었지만, 변화가 있을 때마다 큐도 새로 만든다. 그래서 모든 key에 같은 offset이 들어 있고 순서는{" "}
                        <InlineMath math="k_m"/>의 영향을 받지 않는다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Anytime</strong>: every published plan is{" "}
                        <InlineMath math="\varepsilon"/>-suboptimal on the known map, with
                        the current ε as the bound.</li>
                    <li><strong>Incremental</strong>: a discovery triggers a local repair of the
                        g/rhs values instead of a restart, as in D* Lite.</li>
                    <li><strong>Each step is optimal on the known map</strong>: in this implementation the robot
                        steps only at <InlineMath math="\varepsilon = 1"/>, so each step follows an optimal
                        plan, as in D* Lite. The difference is that a usable plan
                        exists <em>earlier</em>, before ε reaches 1.</li>
                    <li><strong>Cost</strong>: the worst case is still a full search. The ε schedule
                        adds the work of recomputing the keys of OPEN ∪ INCONS at each reopen.</li>
                </ul>}
                ko={<ul>
                    <li><strong>Anytime</strong>: 발표되는 모든 계획의 비용은 현재 알고 있는 지도에서의 최적 비용의 <InlineMath math="\varepsilon"/>배 이내다.</li>
                    <li><strong>Incremental</strong>: 벽을 발견하면 탐색을 다시 시작하지 않고 g/rhs
                        값을 국소적으로 repair한다. D* Lite와 같다.</li>
                    <li><strong>매 걸음이 알고 있는 지도에서 최적이다</strong>: 여기 구현에서 로봇은{" "}
                        <InlineMath math="\varepsilon = 1"/>일 때만 움직이므로, D* Lite처럼 매 걸음이 최적 계획을 따른다. 차이는 ε이 1에 이르기 전에도 쓸 만한
                        계획을 <em>더 일찍</em> 갖는다는 점이다.</li>
                    <li><strong>비용</strong>: 최악의 경우는 여전히 전체 탐색이다. ε 스케줄 때문에
                        reopen마다 OPEN ∪ INCONS의 key를 다시 계산하는 일이 추가된다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    AD* keeps the backward g/rhs values and the move–sense–repair loop of D* Lite.
                    The key function, the vertex update, and the outer loop change. The pseudocode
                    follows this repository, including its offset <InlineMath math="k_m"/>:
                </p>}
                ko={<p>
                    D* Lite의 backward g/rhs와 move–sense–repair 루프는 그대로 쓴다. key 함수와 vertex
                    갱신, 바깥 루프가 달라진다. pseudocode는 offset <InlineMath math="k_m"/>을 포함해 이
                    저장소의 구현을 따른다:
                </p>}
            />
            <Pseudocode code={`key(s):                                                     # 1
    if g[s] > rhs[s]:  return [rhs[s] + ε·h(robot, s) + k_m,  rhs[s]]
    else:              return [g[s]  +   h(robot, s) + k_m,  g[s]]

update_state(u):                                            # 2
    recompute rhs[u];  remove u from OPEN and INCONS
    if g[u] ≠ rhs[u]:
        if u not in CLOSED:  insert u into OPEN with key(u)
        else:                INCONS ← INCONS ∪ {u}

main:
    rhs[goal] ← 0;  insert goal;  sense();  compute_or_improve();  publish
    while robot ≠ goal:
        if ε > 1:                                           # 3
            ε ← max(1, ε − step);  reopen(OPEN ∪ INCONS);  compute_or_improve();  publish
        else:                                               # 4
            robot ← argmin over successors of (c + g);  sense()
            if new walls found:                             # 5
                k_m += h(robot at the last k_m update, robot)
                update_state(each vertex next to a new wall)
                ε ← ε₀;  reopen();  compute_or_improve();  publish`}/>
            <T
                en={<ol>
                    <li>The key is asymmetric. Only over-consistent vertices, whose cost improved, use
                        the inflated heuristic. Vertices whose cost went up use the plain one.</li>
                    <li>This is D* Lite's vertex update with one addition from ARA*: an inconsistent
                        state that was already expanded goes to INCONS instead of OPEN.</li>
                    <li>While ε is above 1, work like ARA*: lower ε, reopen, repair, and publish a
                        plan with a tighter bound.</li>
                    <li>Once the plan is optimal on the known map, work like D* Lite and take one greedy
                        step down the cost field.</li>
                    <li>When a wall is found, increase <InlineMath math="k_m"/>, update the vertices
                        next to it, and raise ε back to <InlineMath math="\varepsilon_0"/> to get a
                        provisional plan quickly. The schedule then lowers ε again.</li>
                </ol>}
                ko={<ol>
                    <li>key가 비대칭이다. 비용이 좋아진 over-consistent vertex에만 inflated
                        heuristic을 쓰고, 비용이 오른 vertex에는 원래 heuristic을 쓴다.</li>
                    <li>D* Lite의 vertex 갱신에 ARA*의 방식을 하나 더했다. 이미 확장된 상태가 다시
                        inconsistent해지면 OPEN 대신 INCONS에 넣는다.</li>
                    <li>ε이 1보다 큰 동안은 ARA*처럼 동작한다. ε을 줄이고, reopen하고, repair하고,
                        한계가 더 좁아진 계획을 발표한다.</li>
                    <li>계획이 알고 있는 지도에서 최적이면 D* Lite처럼 비용 g를 따라 greedy로 한 걸음
                        움직인다.</li>
                    <li>벽을 발견하면 <InlineMath math="k_m"/>을 늘리고, 벽에 인접한 vertex를
                        갱신하고, ε을 <InlineMath math="\varepsilon_0"/>로 되돌려 임시 계획을 빨리
                        얻는다. 그다음 스케줄에 따라 ε을 다시 줄인다.</li>
                </ol>}
            />

            <T
                en={<>
                    <p>
                        The function <code>compute_or_improve</code> is the ComputeOrImprovePath
                        procedure of the paper:
                    </p>
                </>}
                ko={<>
                    <p>
                        <code>compute_or_improve</code>는 논문의 ComputeOrImprovePath 절차다.
                    </p>
                </>}
            />
            <Pseudocode code={`compute_or_improve():
    while min key in OPEN < key(robot) or rhs[robot] ≠ g[robot]:   # 1
        u ← pop_min(OPEN)
        if g[u] > rhs[u]:                                          # 2
            g[u] ← rhs[u];  CLOSED ← CLOSED ∪ {u}
            update_state(p) for each predecessor p of u
        else:                                                      # 3
            g[u] ← ∞
            update_state(u) and update_state(p) for each predecessor p of u`}/>
            <T
                en={<>
                    <ol>
                        <li>
                            The loop runs until the robot's vertex is consistent and no queued
                            vertex could still change it within the bound.
                        </li>
                        <li>
                            An over-consistent vertex takes over its lookahead value and is closed
                            for this pass.
                        </li>
                        <li>
                            An under-consistent vertex is first raised to{" "}
                            <InlineMath math="\infty"/>. It is then over-consistent, unless no route
                            remains, and is queued again with a key based on the new, higher{" "}
                            <InlineMath math="\mathit{rhs}"/>. It is not closed, so a vertex can be
                            expanded twice in one pass, once in each state.
                        </li>
                    </ol>
                </>}
                ko={<>
                    <ol>
                        <li>
                            로봇이 있는 vertex가 consistent해지고, 큐에 남은 어떤 vertex도 한계 안에서 그 값을 바꿀 수 없을 때까지
                            반복한다.
                        </li>
                        <li>
                            over-consistent vertex는 lookahead 값을 받아들이고 이번 패스에서 닫힌다.
                        </li>
                        <li>
                            under-consistent vertex는 먼저 <InlineMath math="\infty"/>로 올린다. 그러면 남은 길이
                            없는 경우를 빼고 over-consistent가 되고, 커진 <InlineMath math="\mathit{rhs}"/>로 계산한
                            key로 큐에 다시 들어간다. 이때는 닫지 않으므로 한 패스에서 vertex가 두 번 확장될 수 있다.
                            under-consistent일 때 한 번, over-consistent일 때 한 번이다.
                        </li>
                    </ol>
                </>}
            />

            <h2>{t("What Is Guaranteed", "보장되는 것")}</h2>
            <T
                en={<>
                    <p>
                        Let <InlineMath math="g^*(s)"/> be the true cost from <InlineMath math="s"/>{" "}
                        to the goal on the known map. When <code>compute_or_improve</code> ends with
                        a finite value at the robot's position <InlineMath math="s_{\text{r}}"/>,
                        the path obtained by always moving to the successor that minimises{" "}
                        <InlineMath math="c + g"/> satisfies
                    </p>
                </>}
                ko={<>
                    <p>
                        알고 있는 지도에서 <InlineMath math="s"/>부터 목표까지의 실제 비용을{" "}
                        <InlineMath math="g^*(s)"/>라 하자. <code>compute_or_improve</code>가 끝나고 로봇의 위치{" "}
                        <InlineMath math="s_{\text{r}}"/>의 값이 유한하면, <InlineMath math="c + g"/>가 가장
                        작은 successor로 계속 이동해 얻는 경로는 다음을 만족한다.
                    </p>
                </>}
            />
            <BlockMath math="g^*(s_{\text{r}}) \;\le\; \mathrm{cost}(\text{path}) \;\le\; g(s_{\text{r}}) \;\le\; \varepsilon\, g^*(s_{\text{r}})"/>
            <Terms items={[
                ["s_{\\text{r}}", t("the robot's current vertex", "로봇의 현재 vertex")],
                ["\\mathrm{cost}(\\text{path})", <T en={<>cost of the path that follows the smallest <InlineMath math="c + g"/></>} ko={<><InlineMath math="c + g"/>가 가장 작은 successor를 따라가는 경로의 비용</>}/>],
                ["g(s_{\\text{r}})", t("value stored by the search", "탐색이 저장한 값")],
                ["g^*", t("optimal cost-to-goal on the known map", "알고 있는 지도에서 목표까지의 최적 비용")],
            ]}/>
            <T
                en={<>
                    <p>
                        The first inequality holds for any path. The other two correspond to the two
                        rows of the key. Likhachev et al. (2005) state the result as their Theorem
                        1, and as Theorem 2 that no state is expanded more than twice in one pass.
                    </p>
                </>}
                ko={<>
                    <p>
                        첫 부등식은 어떤 경로에서나 성립한다. 나머지 둘은 key의 두 경우에 각각 대응한다. Likhachev et al.(2005)의
                        Theorem 1이 이 결과이고, Theorem 2는 한 패스에서 어떤 상태도 두 번보다 많이 확장되지 않는다는 것이다.
                    </p>
                </>}
            />
            <Proof title={t("Proof of the upper bound g ≤ ε g*", "상한 g ≤ ε g*의 증명")}>
                <T
                    en={<>
                        <p>
                            The argument is that of ARA* in the backward direction. Suppose an
                            over-consistent vertex <InlineMath math="s"/> is popped. Follow an optimal
                            path from the goal back to <InlineMath math="s"/> and let{" "}
                            <InlineMath math="u"/> be its first vertex in OPEN, counted from the goal.
                            The vertices between the goal and <InlineMath math="u"/> are consistent, or
                            were expanded in this pass and wait in INCONS. By induction all of them have{" "}
                            <InlineMath math="g \le \varepsilon\, g^*"/>, and one more step gives{" "}
                            <InlineMath math="\mathit{rhs}(u) \le \varepsilon\, g^*(u)"/>.
                        </p>
                        <p>
                            If <InlineMath math="u"/> is over-consistent, the first component of its key
                            equals{" "}
                            <InlineMath math="\mathit{rhs}(u) + \varepsilon h(s_{\text{r}}, u)"/>. If it
                            is under-consistent, the component is{" "}
                            <InlineMath math="g(u) + h(s_{\text{r}}, u)"/>, which is smaller. In both
                            cases, since <InlineMath math="s"/> was popped first,
                        </p>
                    </>}
                    ko={<>
                        <p>
                            ARA*의 논증을 거꾸로 된 방향에 적용한다. over-consistent vertex <InlineMath math="s"/>를
                            꺼냈다고 하자. 목표에서 <InlineMath math="s"/>까지 최적 경로를 거꾸로 따라가면서 OPEN에 있는 첫 vertex를{" "}
                            <InlineMath math="u"/>라 한다. 목표와 <InlineMath math="u"/> 사이의 vertex는
                            consistent하거나, 이번 패스에서 확장되어 INCONS에서 기다리고 있다. 귀납법에 의해 모두{" "}
                            <InlineMath math="g \le \varepsilon\, g^*"/>이고, 한 단계 더 나아가면{" "}
                            <InlineMath math="\mathit{rhs}(u) \le \varepsilon\, g^*(u)"/>다.
                        </p>
                        <p>
                            <InlineMath math="u"/>가 over-consistent이면 key의 첫 성분은{" "}
                            <InlineMath math="\mathit{rhs}(u) + \varepsilon h(s_{\text{r}}, u)"/>다.
                            under-consistent이면 <InlineMath math="g(u) + h(s_{\text{r}}, u)"/>로 이보다 작다.
                            어느 쪽이든 <InlineMath math="s"/>를 먼저 꺼냈으므로 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="\mathit{rhs}(s) \;\le\; \mathit{rhs}(u) + \varepsilon\bigl(h(s_{\text{r}}, u) - h(s_{\text{r}}, s)\bigr) \;\le\; \varepsilon\, g^*(u) + \varepsilon\, c^*(s, u) \;=\; \varepsilon\, g^*(s)"/>
                <Terms items={[
                    ["s", <T en={<>the over-consistent vertex being expanded. It receives <InlineMath math="g(s) = \mathit{rhs}(s)"/></>} ko={<>확장하는 over-consistent vertex. <InlineMath math="g(s) = \mathit{rhs}(s)"/>를 받는다</>}/>],
                    ["u", t("first vertex in OPEN on the optimal path, counted from the goal", "목표에서부터 셀 때 최적 경로에서 OPEN에 있는 첫 vertex")],
                    ["c^*(s, u)", <T en={<>optimal cost from <InlineMath math="s"/> to <InlineMath math="u"/>. Consistency gives <InlineMath math="h(s_{\text{r}}, u) \le h(s_{\text{r}}, s) + c^*(s, u)"/></>} ko={<><InlineMath math="s"/>에서 <InlineMath math="u"/>까지의 최적 비용. consistency에서 <InlineMath math="h(s_{\text{r}}, u) \le h(s_{\text{r}}, s) + c^*(s, u)"/>다</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            At termination the same inequality with{" "}
                            <InlineMath math="s = s_{\text{r}}"/> and{" "}
                            <InlineMath math="h(s_{\text{r}}, s_{\text{r}}) = 0"/> gives{" "}
                            <InlineMath math="g(s_{\text{r}}) \le \varepsilon\, g^*(s_{\text{r}})"/>.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            탐색이 끝났을 때 <InlineMath math="s = s_{\text{r}}"/>,{" "}
                            <InlineMath math="h(s_{\text{r}}, s_{\text{r}}) = 0"/>으로 두면 같은 부등식에서{" "}
                            <InlineMath math="g(s_{\text{r}}) \le \varepsilon\, g^*(s_{\text{r}})"/>를
                            얻는다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <Proof title={t("Proof that the path costs at most g(s_r)", "경로 비용이 g(s_r) 이하라는 증명")}>
                <T
                    en={<>
                        <p>
                            Follow the path from <InlineMath math="x = s_{\text{r}}"/>, which is
                            consistent at termination. As long as every visited vertex has{" "}
                            <InlineMath math="g \ge \mathit{rhs}"/>, each step from{" "}
                            <InlineMath math="y"/> to its best successor <InlineMath math="y'"/>{" "}
                            satisfies <InlineMath math="g(y) \ge \mathit{rhs}(y) = c(y, y') + g(y')"/>,
                            so the cost of the path is at most <InlineMath math="g(x)"/>. The bound
                            could fail only at an under-consistent vertex. Let <InlineMath math="t"/> be
                            the first one on the path. All edge costs are positive, and adding up the
                            steps before <InlineMath math="t"/> gives{" "}
                            <InlineMath math="\mathit{rhs}(x) \ge c(x \to t) + g(t)"/>. Then
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <InlineMath math="x = s_{\text{r}}"/>에서 경로를 따라간다. 탐색이 끝났을 때{" "}
                            <InlineMath math="x"/>는 consistent하다. 지나는 vertex가 모두{" "}
                            <InlineMath math="g \ge \mathit{rhs}"/>이면, <InlineMath math="y"/>에서 가장 좋은
                            successor <InlineMath math="y'"/>로 갈 때마다{" "}
                            <InlineMath math="g(y) \ge \mathit{rhs}(y) = c(y, y') + g(y')"/>이므로 경로의 비용은{" "}
                            <InlineMath math="g(x)"/> 이하다. 이 한계가 깨질 수 있는 곳은 under-consistent vertex뿐이다.
                            경로에서 처음 만나는 under-consistent vertex를 <InlineMath math="t"/>라 하자. edge 비용은 모두
                            양수이고, <InlineMath math="t"/> 앞까지의 단계를 더하면{" "}
                            <InlineMath math="\mathit{rhs}(x) \ge c(x \to t) + g(t)"/>다. 그러면 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="\begin{aligned} k_1(t) &= g(t) + h(s_{\text{r}}, t) \;\le\; g(t) + c(x \to t) + h(s_{\text{r}}, x) \;\le\; \mathit{rhs}(x) + h(s_{\text{r}}, x) \;\le\; k_1(x) \\ k_2(t) &= g(t) \;<\; \mathit{rhs}(x) \;=\; k_2(x) \end{aligned}"/>
                <Terms items={[
                    ["k_1,\\ k_2", t("first and second component of the key", "key의 첫째 성분과 둘째 성분")],
                    ["t", <T en={<>first under-consistent vertex on the path from <InlineMath math="x"/></>} ko={<><InlineMath math="x"/>에서 출발한 경로에서 처음 만나는 under-consistent vertex</>}/>],
                    ["c(x \\to t)", <T en={<>cost of the path from <InlineMath math="x"/> to <InlineMath math="t"/></>} ko={<><InlineMath math="x"/>에서 <InlineMath math="t"/>까지의 경로 비용</>}/>],
                    ["x", <T en={<>here the robot's vertex. The inequality holds for any vertex with <InlineMath math="g \ge \mathit{rhs}"/></>} ko={<>여기서는 로봇의 vertex. <InlineMath math="g \ge \mathit{rhs}"/>인 모든 vertex에서 성립한다</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            Hence{" "}
                            <InlineMath math="\mathit{key}(t) < \mathit{key}(x)"/>. If <InlineMath math="t"/> is in OPEN, the loop would not have stopped, which is a contradiction. It remains to show that an under-consistent vertex is never in INCONS, that is, never closed. When a vertex <InlineMath math="x"/> is closed it has been popped with the smallest key, so by the same inequality its path contains no under-consistent vertex. Later in the pass, the vertices on that path can only decrease their values: a value rises only when an under-consistent vertex is expanded, and the first vertex of the path to become under-consistent would need a successor on the path whose value has already risen. So <InlineMath math="\mathit{rhs}(x)"/> does not rise above <InlineMath math="g(x)"/> while <InlineMath math="x"/> is closed.
                        </p>
                        <p>
                            With the inflated heuristic in the second row of the key,{" "}
                            <InlineMath math="k_1(t)"/> would be{" "}
                            <InlineMath math="g(t) + \varepsilon h(s_{\text{r}}, t)"/>. The first line
                            then fails at <InlineMath math="x = s_{\text{r}}"/>, where{" "}
                            <InlineMath math="k_1(x) = g(x)"/> contains no inflated term to compensate.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            따라서{" "}
                            <InlineMath math="\mathit{key}(t) < \mathit{key}(x)"/>다. <InlineMath math="t"/>가 OPEN에 있다면 루프가 멈추지 않았을 것이므로 모순이다. 남은 것은 under-consistent vertex가 INCONS에 있을 수 없다는 것, 즉 닫힌 vertex가 under-consistent해지지 않는다는 것이다. vertex <InlineMath math="x"/>가 닫힐 때는 key가 가장 작아서 꺼내진 것이므로, 같은 부등식에 의해 <InlineMath math="x"/>에서 출발한 경로에는 under-consistent vertex가 없다. 그 뒤로 이번 패스에서 이 경로 위의 값은 줄어들기만 한다. 값은 under-consistent vertex를 확장할 때만 커지는데, 경로에서 처음으로 under-consistent해지는 vertex가 있으려면 경로 위의 successor 값이 그 전에 이미 커졌어야 하기 때문이다. 그러므로 <InlineMath math="x"/>가 닫혀 있는 동안 <InlineMath math="\mathit{rhs}(x)"/>는 <InlineMath math="g(x)"/>보다 커지지 않는다.
                        </p>
                        <p>
                            key의 둘째 경우에도 inflated heuristic을 쓰면 <InlineMath math="k_1(t)"/>는{" "}
                            <InlineMath math="g(t) + \varepsilon h(s_{\text{r}}, t)"/>가 된다. 이때{" "}
                            <InlineMath math="x = s_{\text{r}}"/>에서 첫 줄이 성립하지 않는다.{" "}
                            <InlineMath math="k_1(x) = g(x)"/>에는 이를 상쇄할 inflated 항이 없기 때문이다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        <strong>Numerical check.</strong> On about 3,400 random grids explored with
                        the repository's code (about 42,000 completed passes), both inequalities
                        held every time and no under-consistent vertex appeared in INCONS. The
                        largest ratio between the cost of a published path and the optimum was 1.59
                        with <InlineMath math="\varepsilon_0 = 2.5"/>. With the inflated heuristic
                        in both rows of the key, the guarantee was violated 7,665 times on the same
                        kind of problem.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>수치 검증.</strong> 무작위 grid 약 3,400개를 저장소 코드로 탐색하면서 끝난 패스 약 42,000번을
                        확인했다. 두 부등식은 매번 성립했고 INCONS에 under-consistent vertex가 들어간 적은 없었다.{" "}
                        <InlineMath math="\varepsilon_0 = 2.5"/>에서 발표된 경로의 비용은 최적의 1.59배를 넘지 않았다. 같은
                        종류의 문제에서 key의 두 경우 모두 heuristic을 inflate하자 보장이 7,665번 깨졌다.
                    </p>
                </>}
            />

            <h2>{t("Worked Example", "손으로 따라가는 예제")}</h2>
            <T
                en={<>
                    <p>
                        The map has 4 rows and 4 columns. The start is (1, 3) and the goal is (3,
                        0). The cells (1, 2) and (3, 1) are blocked, but the robot senses only cells
                        within distance 2, so it knows (1, 2) at the start and not (3, 1). The
                        schedule begins at <InlineMath math="\varepsilon_0 = 2.5"/> with step 0.5.
                    </p>
                </>}
                ko={<>
                    <p>
                        4행 4열 지도에서 시작은 (1, 3), 목표는 (3, 0)이다. (1, 2)와 (3, 1)이 막혀 있지만 로봇은 거리 2 이내의 셀만
                        감지한다. 그래서 출발할 때 (1, 2)는 알고 (3, 1)은 모른다. 스케줄은{" "}
                        <InlineMath math="\varepsilon_0 = 2.5"/>, step 0.5다.
                    </p>
                </>}
            />
            <ExampleGrid
                rows={["....", "..#.", "....", ".#.."]} start={[1, 3]} goal={[3, 0]}
                polylines={[
                    {points: [[3.5, 1.5], [3.5, 2.5], [1.5, 2.5], [0.5, 3.5]], tone: "accent", dashed: true, label: t("first plan, 4.414", "첫 계획, 4.414")},
                    {points: [[3.5, 1.5], [3.5, 2.5], [0.5, 2.5], [0.5, 3.5]], tone: "path", label: t("executed path, 5", "실제로 이동한 경로, 5")},
                ]}
                caption={t("The blocked cell (3, 1) is discovered when the robot reaches (2, 2)", "막힌 셀 (3, 1)은 로봇이 (2, 2)에 도착했을 때 발견된다")}/>
            <T
                en={<>
                    <p>
                        <strong>First plan.</strong> The pass with{" "}
                        <InlineMath math="\varepsilon = 2.5"/> expands (3, 0), (2, 1), (2, 2), (2,
                        3), and (1, 3) with the values <InlineMath math="0"/>,{" "}
                        <InlineMath math="1.414"/>, <InlineMath math="2.414"/>,{" "}
                        <InlineMath math="3.414"/>, and <InlineMath math="4.414"/>. The passes with{" "}
                        <InlineMath math="\varepsilon = 2"/> and <InlineMath math="1.5"/> expand
                        nothing, and the pass with <InlineMath math="\varepsilon = 1"/> expands 4
                        more vertices, which confirms that the plan is optimal on the known map. The
                        robot moves to (2, 3) and (2, 2).
                    </p>
                    <p>
                        <strong>Discovery.</strong> At (2, 2) the sensor reports (3, 1). The
                        diagonal move from (2, 1) to the goal passes the corner of that cell and is
                        no longer legal. The best remaining route from (2, 1) leads through (2, 0),
                        so <InlineMath math="\mathit{rhs}(2, 1)"/> rises from{" "}
                        <InlineMath math="1.414"/> to <InlineMath math="2"/> while{" "}
                        <InlineMath math="g(2, 1) = 1.414"/>. The vertex is under-consistent. The
                        factor returns to 2.5, and the keys without the common offset are:
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>첫 계획.</strong> <InlineMath math="\varepsilon = 2.5"/>인 패스는 (3, 0),
                        (2, 1), (2, 2), (2, 3), (1, 3)을 차례로 확장하고 값은 <InlineMath math="0"/>,{" "}
                        <InlineMath math="1.414"/>, <InlineMath math="2.414"/>,{" "}
                        <InlineMath math="3.414"/>, <InlineMath math="4.414"/>다.{" "}
                        <InlineMath math="\varepsilon = 2"/>와 <InlineMath math="1.5"/>인 패스는 아무것도
                        확장하지 않는다. <InlineMath math="\varepsilon = 1"/>인 패스는 4개를 더 확장해 이 계획이 알고 있는
                        지도에서 최적임을 확인한다. 로봇은 (2, 3), (2, 2)로 이동한다.
                    </p>
                    <p>
                        <strong>발견.</strong> (2, 2)에서 센서가 (3, 1)을 보고한다. (2, 1)에서 목표로 가는 대각 이동은 이 셀의
                        모서리를 지나므로 더는 허용되지 않는다. (2, 1)에서 남은 가장 좋은 길은 (2, 0)을 거치므로{" "}
                        <InlineMath math="\mathit{rhs}(2, 1)"/>이 <InlineMath math="1.414"/>에서{" "}
                        <InlineMath math="2"/>로 커지고 <InlineMath math="g(2, 1) = 1.414"/>는 그대로다. 이
                        vertex는 under-consistent하다. <InlineMath math="\varepsilon"/>은 2.5로 돌아가고, 공통
                        offset을 뺀 key는 다음과 같다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>vertex</th><th>key</th><th>{t("consequence", "결과")}</th></tr>
                </thead>
                <tbody>
                <tr><td>{t("(2,2), the robot", "(2,2), 로봇의 위치")}</td><td><InlineMath math="[2.414;\ 2.414]"/></td><td>{t("consistent with the outdated value 2.414", "갱신되지 않은 값 2.414로 consistent하다")}</td></tr>
                <tr><td>(2,1)</td><td><T en={<><InlineMath math="[1.414 + 1;\ 1.414] = [2.414;\ 1.414]"/></>} ko={<><InlineMath math="[1.414 + 1;\ 1.414] = [2.414;\ 1.414]"/></>}/></td><td>{t("smaller than the key of the robot, expanded", "로봇의 key보다 작으므로 확장된다")}</td></tr>
                <tr><td>{t("(2,1), if inflated", "(2,1), inflate했다면")}</td><td><T en={<><InlineMath math="1.414 + 2.5 \cdot 1 = 3.914"/> in the first component</>} ko={<>첫 성분이 <InlineMath math="1.414 + 2.5 \cdot 1 = 3.914"/></>}/></td><td>{t("the loop stops at once and reports 2.414", "루프가 바로 멈추고 2.414를 보고한다")}</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        <strong>Repair.</strong> The pass expands (2, 1), (2, 2), (3, 2), and (2, 3)
                        as under-consistent vertices, then (2, 1) again with the value 2 and (2, 2)
                        with the value 3. These are 6 expansions. The published path (2, 2), (2, 1),
                        (2, 0), (3, 0) costs 3, which is optimal. With the inflated key the planner
                        would have reported 2.414, less than the true optimum of 3, and the bound
                        would be meaningless. The three passes that lower{" "}
                        <InlineMath math="\varepsilon"/> to 1 expand nothing. The robot then
                        completes the path. The executed cost is 5, with 15 expansions in total and
                        one repair.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>Repair.</strong> 이 패스는 (2, 1), (2, 2), (3, 2), (2, 3)을
                        under-consistent vertex로 확장한 다음, (2, 1)을 값 2로, (2, 2)를 값 3으로 다시 확장한다. 모두
                        6번이다. 발표된 경로 (2, 2), (2, 1), (2, 0), (3, 0)의 비용은 3이고 최적이다. inflated key를 썼다면
                        planner는 실제 최적값 3보다 작은 2.414를 보고했을 것이고, 한계는 의미가 없어진다.{" "}
                        <InlineMath math="\varepsilon"/>을 1까지 줄이는 세 패스는 아무것도 확장하지 않는다. 로봇은 남은 경로를 따라
                        목표에 도착한다. 실제 이동 비용은 5, 전체 확장은 15번, repair는 한 번이다.
                    </p>
                </>}
            />

            <h2>{t("Differences from the Paper and Limits", "논문과 다른 점과 한계")}</h2>
            <T
                en={<>
                    <p>
                        <strong>When the robot moves.</strong> In the paper the planner and the
                        robot run in parallel, and the robot follows the latest published path even
                        when <InlineMath math="\varepsilon > 1"/>. Here the robot waits until{" "}
                        <InlineMath math="\varepsilon = 1"/>. This makes the steps comparable with
                        those of D* Lite but gives up the main practical benefit, since the early
                        paths are published and not used.
                    </p>
                    <p>
                        <strong>When <InlineMath math="\varepsilon"/> is raised.</strong> The paper
                        distinguishes small and large changes. After small changes the current{" "}
                        <InlineMath math="\varepsilon"/> is kept and the solution is repaired. After
                        significant changes it suggests raising <InlineMath math="\varepsilon"/> or
                        planning from scratch. The repository raises{" "}
                        <InlineMath math="\varepsilon"/> to <InlineMath math="\varepsilon_0"/> after
                        every discovery.
                    </p>
                    <p>
                        <strong>When repair does not pay.</strong> Raising a vertex and lowering it
                        again takes two expansions. If a change close to the goal invalidates most
                        of the search tree, the repair can take longer than a new search from the
                        current position, because the backward search is rooted at the goal. Changes
                        near the robot affect only the last part of the tree and are cheap. Since
                        sensors report changes near the robot, this is the usual case in navigation.
                    </p>
                    <p>
                        <strong>What the bound refers to.</strong> The factor{" "}
                        <InlineMath math="\varepsilon"/> compares a plan with the optimum on the map
                        as currently known. It says nothing about the executed path. In the example
                        every plan was within its bound, but the robot travelled 5 where a robot
                        with full knowledge of the map would also have needed 5. On maps with dead
                        ends the executed path can be much longer than the shortest path on the true
                        map, as for D* Lite.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>로봇이 움직이는 시점.</strong> 논문에서는 planner와 로봇이 병렬로 동작하고, 로봇은{" "}
                        <InlineMath math="\varepsilon > 1"/>일 때도 가장 최근에 발표된 경로를 따라간다. 여기서는{" "}
                        <InlineMath math="\varepsilon = 1"/>이 될 때까지 로봇이 기다린다. D* Lite와 걸음을 비교하기는 쉽지만
                        가장 중요한 실용적 이점을 포기한 셈이다. 일찍 나온 경로를 발표만 하고 쓰지 않기 때문이다.
                    </p>
                    <p>
                        <strong><InlineMath math="\varepsilon"/>을 올리는 시점.</strong> 논문은 작은 변화와 큰 변화를
                        구분한다. 변화가 작으면 현재 <InlineMath math="\varepsilon"/>을 유지한 채 해를 repair한다. 변화가 크면{" "}
                        <InlineMath math="\varepsilon"/>을 올리거나 처음부터 다시 계획하라고 제안한다. 저장소는 장애물을 발견할 때마다{" "}
                        <InlineMath math="\varepsilon"/>을 <InlineMath math="\varepsilon_0"/>로 올린다.
                    </p>
                    <p>
                        <strong>repair가 손해인 경우.</strong> vertex의 값을 올렸다가 다시 내리려면 확장이 두 번 필요하다. 탐색의
                        뿌리가 목표에 있으므로, 목표 가까이에서 생긴 변화가 탐색 트리의 대부분을 무효로 만들면 현재 위치에서 새로 탐색하는 것보다
                        repair가 오래 걸릴 수 있다. 로봇 가까이에서 생긴 변화는 트리의 끝부분에만 영향을 주므로 적은 비용으로 처리된다. 센서는 로봇
                        주변의 변화를 보고하므로 navigation에서는 대개 이쪽에 해당한다.
                    </p>
                    <p>
                        <strong>한계가 가리키는 대상.</strong> <InlineMath math="\varepsilon"/>은 현재 알고 있는 지도의
                        최적 비용과 계획을 비교한 값이다. 실제로 이동한 경로에 대해서는 아무것도 말해 주지 않는다. 예제에서는 모든 계획이 한계 안에 있었고,
                        이동한 거리 5는 지도를 다 아는 로봇에게 필요한 거리와 같았다. 막다른 곳이 있는 지도에서는 D* Lite와 마찬가지로 이동한 경로가
                        실제 지도의 최단 경로보다 훨씬 길 수 있다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox uses the same unknown maps as the D* Lite page. The robot starts with a
                    known map that has no walls, so the very first plan costs the same for any{" "}
                    <InlineMath math="\varepsilon_0"/>, 15 expansions on the trap map. The difference
                    appears after a wall is found. When the robot meets the C-shaped wall on that
                    map, <InlineMath math="\varepsilon_0 = 2.5"/> gives a provisional plan after 52
                    expansions, while <InlineMath math="\varepsilon_0 = 1"/> needs 82 for its first
                    plan. The publication counter goes up each time a plan is issued, and every
                    discovery issues new ones.
                </p>}
                ko={<p>
                    sandbox는 D* Lite 페이지와 같은 모르는 지도를 쓴다. 출발할 때는 알고 있는 벽이 없으므로 맨 처음 계획은 <InlineMath math="\varepsilon_0"/>와 상관없이 같은
                    비용이 든다. trap 맵에서는 15개를 확장한다. 차이는 벽을 발견한 뒤에 나타난다.
                    이 맵에서 로봇이 C자 벽에 막혔을 때, <InlineMath math="\varepsilon_0 = 2.5"/>면
                    52개를 확장한 뒤 임시 계획이 나오고 <InlineMath math="\varepsilon_0 = 1"/>이면
                    82개를 확장해야 첫 계획이 나온다. 발표 카운터는 계획이 나올 때마다 올라가며,
                    벽을 발견할 때마다 새 계획이 발표된다.
                </p>}
            />
            <AdStarSandbox/>
            <TraceReplay algo="ad_star" maps={["dstar_trap01", "maze01"]} label={t(
                "Traces recorded from the repository's AD* demo on the benchmark maps. Repairs and new plans appear between robot steps",
                "저장소의 AD* demo를 벤치마크 맵에서 실행해 기록한 trace. 로봇이 한 걸음씩 가는 사이에 repair와 새 계획이 나타난다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation is the D* Lite loop with the asymmetric key, CLOSED/INCONS
                    bookkeeping, and the ε schedule added.
                </p>}
                ko={<p>
                    구현은 D* Lite 루프에 비대칭 key, CLOSED/INCONS 관리, ε 스케줄을 더한 것이다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/search/ad_star.py",
                            code: adPy,
                            href: `${REPO}/python/navigation/global_planning/search/ad_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/search/ad_star.cpp",
                            code: adCpp,
                            href: `${REPO}/cpp/src/global_planning/search/ad_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete AD* implementation",
                    "AD* 전체 구현",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    M. Likhachev, D. Ferguson, G. Gordon, A. Stentz, S. Thrun,{" "}
                    <a href="https://cdn.aaai.org/ICAPS/2005/ICAPS05-027.pdf" target="_blank"
                       rel="noopener noreferrer">
                        <em>Anytime Dynamic A*: An Anytime, Replanning Algorithm</em>
                    </a>,
                    International Conference on Automated Planning and Scheduling (ICAPS), 2005.
                </li>
                <li>
                    S. Koenig, M. Likhachev,{" "}
                    <a href="https://cdn.aaai.org/AAAI/2002/AAAI02-072.pdf" target="_blank"
                       rel="noopener noreferrer">
                        <em>D* Lite</em>
                    </a>,
                    AAAI Conference on Artificial Intelligence, 2002.
                </li>
                <li>
                    M. Likhachev, G. Gordon, S. Thrun,{" "}
                    <a href="https://www.cs.cmu.edu/~maxim/files/aranips03.pdf" target="_blank"
                       rel="noopener noreferrer">
                        <em>ARA*: Anytime A* with Provable Bounds on Sub-Optimality</em>
                    </a>,
                    Advances in Neural Information Processing Systems (NIPS), 2003.
                </li>
                <li>
                    M. Likhachev, D. Ferguson, G. Gordon, A. Stentz, S. Thrun,{" "}
                    <a href="https://doi.org/10.1016/j.artint.2007.11.009" target="_blank"
                       rel="noopener noreferrer">
                        <em>Anytime Search in Dynamic Graphs</em>
                    </a>,
                    Artificial Intelligence, 172(14):1613–1643, 2008.
                </li>
            </ol>
        </>
    )
}

export default AdStar
