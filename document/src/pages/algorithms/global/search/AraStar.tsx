import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import Proof from "../../../../components/Proof";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import AraStarSandbox from "../../../../components/panels/global/ara_star/AraStarSandbox";
import araPy from "../../../../../../python/navigation/global_planning/search/ara_star.py?raw";
import araCpp from "../../../../../../cpp/src/global_planning/search/ara_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const AraStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A planner on a robot often cannot wait for the optimal path, because the control
                    loop has a deadline. It needs a usable path now, and a better one if there is
                    time left. ARA* (Likhachev, Gordon &amp; Thrun, 2003) runs a sequence of
                    weighted-A* searches. The first one quickly returns a path with a bound on its
                    suboptimality, and the later ones improve it toward the optimum while reusing
                    what has already been computed.
                </p>}
                ko={<p>
                    로봇의 planner는 최적 경로가 나올 때까지 기다릴 수 없는 경우가 많다. 제어
                    루프에 마감 시간이 있기 때문이다. 우선 쓸 만한 경로가 필요하고, 시간이 남으면
                    그 경로를 개선하면 된다. ARA*(Likhachev, Gordon &amp; Thrun, 2003)는 weighted
                    A* 탐색을 연달아 돌린다. 첫 탐색이 suboptimality bound가 보장된 경로를 빠르게 내놓고,
                    이후 탐색은 이미 계산한 결과를 재사용하며 최적에 가까워진다.
                </p>}
            />

            <h2>{t("Weighted A* with a Decreasing Inflation Factor", "inflation factor를 줄여 가는 Weighted A*")}</h2>
            <T
                en={<>
                    <p>
                        The input is that of A*: a graph with non-negative edge costs, a start, a
                        goal, and a consistent heuristic <InlineMath math="h"/>. In addition there
                        is a deadline that is not known in advance. The output is a sequence of
                        paths of non-increasing cost, each with a factor{" "}
                        <InlineMath math="\varepsilon"/> that bounds its cost relative to the
                        optimum. The graph does not change during planning.
                    </p>
                </>}
                ko={<>
                    <p>
                        입력은 A*와 같다. 음수가 아닌 비용의 그래프, 시작점, 목표, consistent한 heuristic{" "}
                        <InlineMath math="h"/>가 주어진다. 여기에 미리 알 수 없는 마감 시간이 더해진다. 출력은 비용이 늘지 않는 경로의
                        나열이고, 경로마다 최적 비용에 대한 비율의 상한 <InlineMath math="\varepsilon"/>이 붙는다. 계획하는 동안
                        그래프는 변하지 않는다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <p>
                        As the A* page showed, ordering the frontier by{" "}
                        <InlineMath math="f = g + \varepsilon h"/> with{" "}
                        <InlineMath math="\varepsilon > 1"/> makes the search greedier. It usually
                        expands far fewer nodes, and the path costs at most{" "}
                        <InlineMath math="\varepsilon"/> times the optimum. This suggests a schedule:
                        search with a large <InlineMath math="\varepsilon_0"/> to get a usable path
                        fast, rerun with <InlineMath math="\varepsilon_0 - 0.5"/>, and keep lowering
                        it until <InlineMath math="\varepsilon = 1"/> gives the optimum. This works,
                        but each rerun repeats most of the previous one.
                    </p>
                    <p>
                        ARA* makes the reruns share state. All iterations keep
                        one <InlineMath math="g"/> table and one search tree. When an iteration
                        finds a shorter route to a state it has <em>already expanded</em>, it does
                        not expand the state again right away. The state goes into a set called{" "}
                        <strong>INCONS</strong>. The next iteration starts its queue from
                        OPEN ∪ INCONS with keys recomputed under the smaller{" "}
                        <InlineMath math="\varepsilon"/>. Later iterations therefore expand only
                        the states that the new <InlineMath math="\varepsilon"/> makes necessary.
                    </p>
                </>}
                ko={<>
                    <p>
                        A* 페이지에서 본 것처럼 frontier를{" "}
                        <InlineMath math="f = g + \varepsilon h"/>,{" "}
                        <InlineMath math="\varepsilon > 1"/>로 정렬하면 탐색이 greedy해진다. 확장
                        수는 보통 크게 줄고, 경로 비용은 최적의 <InlineMath math="\varepsilon"/>배를
                        넘지 않는다. 그러면 큰 <InlineMath math="\varepsilon_0"/>로 쓸 만한 경로를
                        먼저 얻고, <InlineMath math="\varepsilon_0 - 0.5"/>로 다시 탐색하고,{" "}
                        <InlineMath math="\varepsilon = 1"/>에서 최적을 얻을 때까지 값을 줄여 가는
                        방법을 생각할 수 있다. 동작은 하지만 매번 직전 탐색의 대부분을 되풀이하는
                        낭비가 있다.
                    </p>
                    <p>
                        ARA*는 이 재실행들이 상태를 공유하게 만든다. 모든 반복이{" "}
                        <InlineMath math="g"/> 테이블 하나와 탐색 트리 하나를 같이 쓴다. 어떤
                        반복이 <em>이미 확장한</em> 상태로 가는 더 짧은 길을 찾으면 바로 재확장하지
                        않고 <strong>INCONS</strong>라는 집합에 담아 둔다. 다음 반복은
                        OPEN ∪ INCONS의 key를 작아진 <InlineMath math="\varepsilon"/>으로 다시
                        계산해 큐를 만든다. 그래서 뒤의 반복은 새 <InlineMath math="\varepsilon"/>{" "}
                        때문에 확장이 필요해진 상태만 확장한다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <p>
                        <strong>Which states have to be expanded again.</strong> Likhachev et al.
                        describe the shared state with one more value per state. Let{" "}
                        <InlineMath math="v(s)"/> be the value that <InlineMath math="g(s)"/> had
                        when <InlineMath math="s"/> was last expanded, and{" "}
                        <InlineMath math="\infty"/> if it has never been expanded. Expanding{" "}
                        <InlineMath math="s"/> relaxes its edges with the value{" "}
                        <InlineMath math="v(s)"/>, so at any time
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>다시 확장해야 하는 상태.</strong> Likhachev et al.은 공유하는 상태를 설명하려고 상태마다 값을 하나
                        더 둔다. <InlineMath math="s"/>를 마지막으로 확장했을 때의 <InlineMath math="g(s)"/>를{" "}
                        <InlineMath math="v(s)"/>라 하고, 확장한 적이 없으면 <InlineMath math="\infty"/>로 둔다.{" "}
                        <InlineMath math="s"/>를 확장하면 <InlineMath math="v(s)"/>의 값으로 edge를 relax 하므로
                        언제나 다음이 성립한다.
                    </p>
                </>}
            />
            <BlockMath math="g(s') \;\le\; v(s) + c(s, s') \qquad \text{for every edge } (s, s')"/>
            <Terms items={[
                ["v(s)", <T en={<><strong>new term:</strong> value of <InlineMath math="g(s)"/> at the last expansion of <InlineMath math="s"/>, or <InlineMath math="\infty"/></>} ko={<><strong>새로 추가된 항.</strong> <InlineMath math="s"/>를 마지막으로 확장했을 때의 <InlineMath math="g(s)"/>. 확장한 적이 없으면 <InlineMath math="\infty"/></>}/>],
                ["g(s')", <T en={<>cost of the best path to the successor <InlineMath math="s'"/> found so far</>} ko={<>successor <InlineMath math="s'"/>까지 지금까지 찾은 가장 싼 경로의 비용</>}/>],
                ["c(s, s')", t("edge cost", "edge 비용")],
            ]}/>
            <T
                en={<>
                    <p>
                        A state with <InlineMath math="v(s) = g(s)"/> is <em>consistent</em>: its
                        successors already know its current cost, and expanding it again changes
                        nothing. A state with <InlineMath math="v(s) > g(s)"/> is{" "}
                        <em>inconsistent</em>: an improvement has not yet been passed on. In plain
                        A* the inconsistent states are exactly the states in OPEN. In ARA* an
                        inconsistent state may also be closed in the current iteration, and INCONS
                        stores these. The set OPEN ∪ INCONS therefore contains every state whose
                        expansion can still change something, and it is all that the next iteration
                        needs. (The implementation does not store <InlineMath math="v"/>. Membership
                        in the two sets carries the same information.)
                    </p>
                </>}
                ko={<>
                    <p>
                        <InlineMath math="v(s) = g(s)"/>인 상태를 <em>consistent</em>하다고 한다. successor들이
                        이미 현재 비용을 알고 있으므로 다시 확장해도 바뀌는 것이 없다. <InlineMath math="v(s) > g(s)"/>이면{" "}
                        <em>inconsistent</em>하다. 줄어든 비용을 아직 이웃에 전달하지 않은 상태다. A*에서는 inconsistent한 상태가
                        OPEN에 있는 상태와 정확히 같다. ARA*에서는 이번 반복에서 이미 닫힌 상태가 inconsistent해질 수 있고, 이런 상태를
                        INCONS에 담는다. 따라서 OPEN ∪ INCONS에는 확장했을 때 무언가 바뀔 수 있는 상태가 모두 들어 있고, 다음 반복에는 이
                        집합만 있으면 된다. (구현은 <InlineMath math="v"/>를 저장하지 않는다. 두 집합에 속하는지 여부가 같은 정보를
                        담는다.)
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Anytime</strong>: a usable path is available after the first
                        iteration, and interrupting later still leaves the best path so far.</li>
                    <li><strong>Bounded suboptimality for every path</strong>: the path
                        found at inflation <InlineMath math="\varepsilon"/> costs at most{" "}
                        <InlineMath math="\varepsilon \cdot C^*"/>, where{" "}
                        <InlineMath math="C^*"/> is the optimal cost. The final iteration
                        (<InlineMath math="\varepsilon = 1"/>) is optimal.</li>
                    <li><strong>Monotone improvement</strong>: the path cost never increases
                        across iterations.</li>
                    <li><strong>Reuse</strong>: the whole schedule usually takes much less work than
                        running weighted A* from scratch for each{" "}
                        <InlineMath math="\varepsilon"/>. The sandbox below compares the two. The
                        worst case is still <InlineMath math="O(b^d)"/>, as for A*.</li>
                </ul>}
                ko={<ul>
                    <li><strong>Anytime</strong>: 첫 반복이 끝나면 쓸 만한 경로가 생기고, 그 뒤
                        언제 중단해도 그때까지의 최선 경로가 남는다.</li>
                    <li><strong>경로마다 suboptimality bound 보장</strong>: inflation factor{" "}
                        <InlineMath math="\varepsilon"/>에서 찾은 경로의 비용은 최대{" "}
                        <InlineMath math="\varepsilon \cdot C^*"/>다. <InlineMath math="C^*"/>는 최적
                        비용이다. 마지막 반복(<InlineMath math="\varepsilon = 1"/>)의 경로는
                        최적이다.</li>
                    <li><strong>단조 개선</strong>: 반복이 진행되어도 경로 비용은 늘지 않는다.</li>
                    <li><strong>재사용</strong>: 스케줄 전체의 작업량은{" "}
                        <InlineMath math="\varepsilon"/>마다 weighted A*를 처음부터 돌리는 것보다
                        보통 훨씬 적다. 아래 sandbox에서 두 수치를 비교할 수 있다. 최악의 경우는
                        A*와 같은 <InlineMath math="O(b^d)"/>다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    All iterations share one search state (<InlineMath math="g"/>, parents, OPEN,
                    CLOSED, INCONS). <code>improve_path</code> is weighted A* with two changes. Its
                    stopping test compares the goal's cost with the smallest key in the queue, and
                    an improved state that is already closed goes to INCONS instead of the queue:
                </p>}
                ko={<p>
                    모든 반복이 탐색 상태 한 벌(<InlineMath math="g"/>, 부모, OPEN, CLOSED,
                    INCONS)을 공유한다. <code>improve_path</code>는 weighted A*에서 두 가지를 바꾼
                    것이다. 종료 검사는 goal의 비용을 큐의 최소 key와 비교하고, 비용이 개선됐지만
                    이미 닫힌 상태는 큐 대신 INCONS로 보낸다:
                </p>}
            />
            <Pseudocode code={`improve_path(ε):
    while OPEN not empty and g[goal] > min key in OPEN:            # 1
        s ← pop_min(OPEN);  CLOSED ← CLOSED ∪ {s}
        for each neighbor n' with edge cost c(s, n'):
            if g[s] + c(s, n') < g[n']:
                g[n'] ← g[s] + c(s, n');  parent[n'] ← s
                if n' not in CLOSED:
                    push n' into OPEN with key g[n'] + ε·h(n')
                else:
                    INCONS ← INCONS ∪ {n'}                         # 2

main:
    ε ← ε₀;  g[start] ← 0;  push start
    loop:
        improve_path(ε)
        publish path to goal                                       # 3
        if ε = 1: stop
        ε ← max(1, ε − step)
        OPEN ← OPEN ∪ INCONS, re-keyed with new ε;  INCONS ← ∅     # 4
        CLOSED ← ∅`}/>
            <T
                en={<ol>
                    <li>Stop when the goal's cost is no larger than the smallest key in OPEN. At
                        that point the <InlineMath math="\varepsilon"/>-bound already holds, so this
                        iteration needs no further expansion.</li>
                    <li>If a cheaper route reaches an already-expanded state, defer it. Expanding the
                        state again now could trigger a chain of re-expansions, and the next
                        iteration will process it under a smaller{" "}
                        <InlineMath math="\varepsilon"/>.</li>
                    <li>Each published path costs at most <InlineMath math="\varepsilon"/> times the
                        optimum. The caller can act on it or wait for the next one.</li>
                    <li>The frontier and the deferred states together become the new frontier,
                        reordered under the smaller <InlineMath math="\varepsilon"/>. CLOSED is
                        cleared so that improved states can be expanded again.</li>
                </ol>}
                ko={<ol>
                    <li>goal의 비용이 OPEN의 최소 key 이하가 되면 멈춘다. 이때 이미{" "}
                        <InlineMath math="\varepsilon"/>-suboptimality bound가 성립하므로 이번 반복에서는 더 확장할
                        필요가 없다.</li>
                    <li>이미 확장한 상태로 가는 더 싼 길이 나오면 처리를 미룬다. 지금 재확장하면
                        재확장이 연쇄로 이어질 수 있고, 다음 반복이 더 작은{" "}
                        <InlineMath math="\varepsilon"/>으로 처리하게 된다.</li>
                    <li>publish하는 경로의 비용은 최적의 <InlineMath math="\varepsilon"/>배 이내다.
                        호출자는 이 경로로 바로 움직여도 되고 다음 경로를 기다려도 된다.</li>
                    <li>frontier와 미뤄 둔 상태를 합쳐 작아진{" "}
                        <InlineMath math="\varepsilon"/> 기준으로 다시 정렬하면 새 frontier가 된다.
                        CLOSED는 비워서 개선된 상태를 다시 확장할 수 있게 한다.</li>
                </ol>}
            />

            <h2>{t("Why the Bound Holds", "suboptimality bound가 성립하는 이유")}</h2>
            <T
                en={<p>
                    The guarantee follows from the order of expansion, the stopping test, and a
                    consistent heuristic.
                </p>}
                ko={<p>
                    이 보장은 확장 순서, 종료 검사, consistent한 heuristic에서 나온다.
                </p>}
            />
            <Proof title={t("Theorem (ε-suboptimality at publication)", "정리 (발표 시점의 ε-suboptimality)")}>
                <T
                    en={<>
                        <p>
                            <strong>Assumptions.</strong> <InlineMath math="h"/> is consistent and{" "}
                            <InlineMath math="h(\text{goal}) = 0"/>. By the construction above, every
                            state with <InlineMath math="v \ne g"/> is in OPEN ∪ INCONS, and every state
                            in INCONS has been expanded in the current iteration.
                        </p>
                        <p>
                            <strong>Claim.</strong> Whenever a state <InlineMath math="s"/> is expanded
                            with inflation <InlineMath math="\varepsilon"/>,{" "}
                            <InlineMath math="g(s) \le \varepsilon\, g^*(s)"/>.
                        </p>
                        <p>
                            The proof is by induction on the order of expansions in the iteration. Let{" "}
                            <InlineMath math="u_0, u_1, \dots, u_k"/> be an optimal path from the start{" "}
                            <InlineMath math="u_0"/> to <InlineMath math="s = u_k"/>, and let{" "}
                            <InlineMath math="u_i"/> be its first state in OPEN. It exists because{" "}
                            <InlineMath math="s"/> itself is in OPEN.
                        </p>
                        <p>
                            <strong>Step 1: <InlineMath math="v(u_j) \le \varepsilon\, g^*(u_j)"/> for{" "}
                            <InlineMath math="j < i"/>.</strong> For <InlineMath math="j = 0"/>, the start has been expanded with <InlineMath math="v(u_0) = 0"/>. For <InlineMath math="j > 0"/>,{" "}
                            <InlineMath math="u_j"/> is not in OPEN, so there are two cases. If it is in
                            INCONS, it was expanded earlier in this iteration, and the induction
                            hypothesis gives <InlineMath math="v(u_j) \le \varepsilon\, g^*(u_j)"/>.
                            Otherwise it is consistent, and
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> <InlineMath math="h"/>는 consistent하고{" "}
                            <InlineMath math="h(\text{goal}) = 0"/>이다. 앞의 구성에 의해{" "}
                            <InlineMath math="v \ne g"/>인 상태는 모두 OPEN ∪ INCONS에 있고, INCONS에 있는 상태는 모두 이번
                            반복에서 확장된 것이다.
                        </p>
                        <p>
                            <strong>주장.</strong> 상태 <InlineMath math="s"/>를 inflation factor{" "}
                            <InlineMath math="\varepsilon"/>으로 확장할 때마다{" "}
                            <InlineMath math="g(s) \le \varepsilon\, g^*(s)"/>다.
                        </p>
                        <p>
                            이번 반복에서 확장한 순서에 대한 귀납법으로 증명한다. 시작점 <InlineMath math="u_0"/>에서{" "}
                            <InlineMath math="s = u_k"/>까지의 최적 경로를{" "}
                            <InlineMath math="u_0, u_1, \dots, u_k"/>라 하고, 이 중 OPEN에 있는 첫 상태를{" "}
                            <InlineMath math="u_i"/>라 하자. <InlineMath math="s"/> 자신이 OPEN에 있으므로{" "}
                            <InlineMath math="u_i"/>는 반드시 있다.
                        </p>
                        <p>
                            <strong>1단계:{" "}
                            <InlineMath math="j < i"/>이면 <InlineMath math="v(u_j) \le \varepsilon\, g^*(u_j)"/>다.</strong> <InlineMath math="j = 0"/>이면 시작점은 <InlineMath math="v(u_0) = 0"/>으로 확장되었다. <InlineMath math="j > 0"/>이면{" "}
                            <InlineMath math="u_j"/>는 OPEN에 없으므로 두 경우가 있다. INCONS에 있다면 이번 반복에서 먼저 확장된
                            상태이므로 귀납 가정에서 <InlineMath math="v(u_j) \le \varepsilon\, g^*(u_j)"/>다. 그렇지
                            않으면 consistent하고 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="v(u_j) = g(u_j) \;\le\; v(u_{j-1}) + c(u_{j-1}, u_j) \;\le\; \varepsilon\, g^*(u_{j-1}) + c(u_{j-1}, u_j) \;\le\; \varepsilon\, g^*(u_j)"/>
                <Terms items={[
                    ["u_j", <T en={<><InlineMath math="j"/>-th state of an optimal path from the start to <InlineMath math="s"/></>} ko={<>시작점에서 <InlineMath math="s"/>까지 가는 최적 경로의 <InlineMath math="j"/>번째 상태</>}/>],
                    ["v,\\ g", t("cost at the last expansion, and current cost", "마지막 확장 때의 비용과 현재 비용")],
                    ["g^*(u_j)", <T en={<>optimal cost from the start. On an optimal path <InlineMath math="g^*(u_j) = g^*(u_{j-1}) + c(u_{j-1}, u_j)"/></>} ko={<>시작점에서의 최적 비용. 최적 경로 위에서는 <InlineMath math="g^*(u_j) = g^*(u_{j-1}) + c(u_{j-1}, u_j)"/>다</>}/>],
                    ["\\varepsilon", <T en={<>current inflation factor, <InlineMath math="\varepsilon \ge 1"/></>} ko={<>현재의 inflation factor. <InlineMath math="\varepsilon \ge 1"/>이다</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            <strong>Step 2:{" "}
                            <InlineMath math="g(u_i) \le \varepsilon\, g^*(u_i)"/>.</strong> This is the
                            same chain with <InlineMath math="u_i"/> in place of{" "}
                            <InlineMath math="u_j"/>, without the first equality.
                        </p>
                        <p>
                            <strong>Step 3: from <InlineMath math="u_i"/> to{" "}
                            <InlineMath math="s"/>.</strong> The state <InlineMath math="s"/> is popped
                            although <InlineMath math="u_i"/> is in OPEN, so{" "}
                            <InlineMath math="g(s) + \varepsilon h(s) \le g(u_i) + \varepsilon h(u_i)"/>,
                            and
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>2단계:{" "}
                            <InlineMath math="g(u_i) \le \varepsilon\, g^*(u_i)"/>다.</strong> 위 부등식에서 첫
                            등호를 빼고 <InlineMath math="u_j"/> 자리에 <InlineMath math="u_i"/>를 넣으면 된다.
                        </p>
                        <p>
                            <strong>3단계: <InlineMath math="u_i"/>에서 <InlineMath math="s"/>로.</strong>{" "}
                            <InlineMath math="u_i"/>가 OPEN에 있는데 <InlineMath math="s"/>를 꺼냈으므로{" "}
                            <InlineMath math="g(s) + \varepsilon h(s) \le g(u_i) + \varepsilon h(u_i)"/>다.
                            따라서 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="g(s) \;\le\; g(u_i) + \varepsilon\bigl(h(u_i) - h(s)\bigr) \;\le\; \varepsilon\, g^*(u_i) + \varepsilon\, c^*(u_i, s) \;=\; \varepsilon\, g^*(s)"/>
                <Terms items={[
                    ["u_i", t("first state of the optimal path that is in OPEN", "최적 경로에서 OPEN에 있는 첫 상태")],
                    ["h", <T en={<>heuristic. Consistency gives <InlineMath math="h(u_i) \le c^*(u_i, s) + h(s)"/></>} ko={<>heuristic. consistent이므로 <InlineMath math="h(u_i) \le c^*(u_i, s) + h(s)"/>다</>}/>],
                    ["c^*(u_i, s)", <T en={<>optimal cost from <InlineMath math="u_i"/> to <InlineMath math="s"/></>} ko={<><InlineMath math="u_i"/>에서 <InlineMath math="s"/>까지의 최적 비용</>}/>],
                    ["g^*(s)", <T en={<>optimal cost from the start to <InlineMath math="s"/></>} ko={<>시작점에서 <InlineMath math="s"/>까지의 최적 비용</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            <strong>At publication.</strong> Apply the steps to an optimal path that
                            ends at the goal. If none of its states before the goal is in OPEN, step 1
                            and the relaxation inequality give{" "}
                            <InlineMath math="g(\text{goal}) \le \varepsilon C^*"/> directly. Otherwise
                            let <InlineMath math="u_i"/> be the first one in OPEN. The loop stopped
                            because <InlineMath math="g(\text{goal})"/> is at most every key in OPEN, so
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>발표 시점.</strong> 목표에서 끝나는 최적 경로에 위 단계를 적용한다. 목표 앞의 상태 중 OPEN에 있는 것이
                            없으면 1단계와 relax 부등식에서 바로{" "}
                            <InlineMath math="g(\text{goal}) \le \varepsilon C^*"/>가 나온다. 있다면 그중 첫 상태를{" "}
                            <InlineMath math="u_i"/>라 한다. 루프는 <InlineMath math="g(\text{goal})"/>이 OPEN의
                            모든 key 이하여서 멈췄으므로 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="g(\text{goal}) \;\le\; g(u_i) + \varepsilon h(u_i) \;\le\; \varepsilon\bigl(g^*(u_i) + c^*(u_i, \text{goal})\bigr) \;=\; \varepsilon C^*"/>
                <Terms items={[
                    ["C^*", <T en={<>cost of an optimal path to the goal, <InlineMath math="g^*(\text{goal})"/></>} ko={<>목표까지의 최적 비용. <InlineMath math="g^*(\text{goal})"/>과 같다</>}/>],
                    ["h(u_i)", <T en={<>at most <InlineMath math="c^*(u_i, \text{goal})"/>, because a consistent <InlineMath math="h"/> with <InlineMath math="h(\text{goal}) = 0"/> is admissible</>} ko={<><InlineMath math="h(\text{goal}) = 0"/>이고 consistent한 <InlineMath math="h"/>는 admissible이므로 <InlineMath math="c^*(u_i, \text{goal})"/> 이하다</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            The path read off the parent pointers costs at most{" "}
                            <InlineMath math="g(\text{goal})"/>, since a parent may have been improved
                            after it was last expanded. With <InlineMath math="\varepsilon = 1"/> the
                            published path is optimal. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            <strong>Work per iteration.</strong> A state is put into OPEN only while it
                            is not in CLOSED, and it enters CLOSED when it is expanded. Each state is
                            therefore expanded at most once per call of <code>improve_path</code>.
                        </p>
                    </>}
                    ko={<>
                        <p>
                            부모 포인터를 따라 읽은 경로의 비용은 <InlineMath math="g(\text{goal})"/> 이하다. 어떤 부모는 마지막으로
                            확장된 뒤에 비용이 더 줄었을 수 있기 때문이다. <InlineMath math="\varepsilon = 1"/>이면 발표하는 경로는
                            최적이다. <InlineMath math="\blacksquare"/>
                        </p>
                        <p>
                            <strong>반복당 작업량.</strong> 상태는 CLOSED에 없을 때만 OPEN에 들어가고, 확장되면 CLOSED에 들어간다.
                            따라서 <code>improve_path</code>를 한 번 호출하는 동안 각 상태는 많아야 한 번 확장된다.
                        </p>
                    </>}
                />
            </Proof>
            <T
                en={<>
                    <p>
                        <strong>A tighter bound.</strong> The factor{" "}
                        <InlineMath math="\varepsilon"/> holds for the worst case, and the search
                        state often proves more. On an optimal path let <InlineMath math="u_i"/> be
                        the first state in OPEN ∪ INCONS. All earlier states are consistent, so by
                        the argument of step 1 with factor 1 they have <InlineMath math="g = g^*"/>,
                        and also <InlineMath math="g(u_i) = g^*(u_i)"/>. Hence{" "}
                        <InlineMath math="g(u_i) + h(u_i) \le C^*"/> with the heuristic <em>not</em>{" "}
                        inflated, and the paper reports
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>더 좁은 한계.</strong> <InlineMath math="\varepsilon"/>은 최악의 경우에 대한 한계이고,
                        탐색 상태에서 더 강한 결론을 얻을 수 있을 때가 많다. 최적 경로에서 OPEN ∪ INCONS에 있는 첫 상태를{" "}
                        <InlineMath math="u_i"/>라 하자. 그 앞의 상태는 모두 consistent하므로, 1단계의 논증을 계수 1로 적용하면{" "}
                        <InlineMath math="g = g^*"/>이고 <InlineMath math="g(u_i) = g^*(u_i)"/>도 성립한다.
                        따라서 inflate하지 <em>않은</em> heuristic으로{" "}
                        <InlineMath math="g(u_i) + h(u_i) \le C^*"/>다. 논문은 다음 값을 한계로 보고한다.
                    </p>
                </>}
            />
            <BlockMath math="\varepsilon' \;=\; \min\!\left(\varepsilon,\;\; \frac{g(\text{goal})}{\min_{s \in \text{OPEN} \cup \text{INCONS}} \bigl(g(s) + h(s)\bigr)}\right)"/>
            <Terms items={[
                ["\\varepsilon'", <T en={<><strong>new term:</strong> bound proved for the published path. A value below 1 means that the path is optimal</>} ko={<><strong>새로 추가된 항.</strong> 발표한 경로에 대해 증명된 한계. 1보다 작으면 경로가 최적이라는 뜻이다</>}/>],
                ["g(\\text{goal})", t("cost of the published path", "발표한 경로의 비용")],
                ["g(s) + h(s)", <T en={<>lower bound contributed by an inconsistent state, with the heuristic not inflated. The minimum is at most <InlineMath math="C^*"/> or no better path exists</>} ko={<>inconsistent한 상태가 주는 하한. heuristic을 inflate하지 않는다. 최솟값은 <InlineMath math="C^*"/> 이하이거나, 더 나은 경로가 없다</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        If <InlineMath math="\varepsilon' \le 1"/> after an early iteration, the
                        remaining iterations can be skipped. This repository does not compute{" "}
                        <InlineMath math="\varepsilon'"/>. It reports{" "}
                        <InlineMath math="\varepsilon"/> and always runs the whole schedule.
                    </p>
                </>}
                ko={<>
                    <p>
                        앞쪽 반복에서 이미 <InlineMath math="\varepsilon' \le 1"/>이면 남은 반복을 생략할 수 있다. 이 저장소는{" "}
                        <InlineMath math="\varepsilon'"/>을 계산하지 않는다.{" "}
                        <InlineMath math="\varepsilon"/>을 한계로 쓰고 스케줄을 항상 끝까지 실행한다.
                    </p>
                </>}
            />

            <h2>{t("Worked Example", "손으로 따라가는 예제")}</h2>
            <T
                en={<>
                    <p>
                        A graph with four states shows INCONS at work. The edges are S→C with cost
                        1, S→D with 5, C→D with 3, and D→G with 5. The heuristic values are{" "}
                        <InlineMath math="h(S) = 4"/>, <InlineMath math="h(C) = 3"/>,{" "}
                        <InlineMath math="h(D) = 1"/>, and <InlineMath math="h(G) = 0"/>, which is
                        consistent. The optimal path S → C → D → G costs 9. The schedule is{" "}
                        <InlineMath math="\varepsilon = 2.5, 2, 1.5, 1"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        상태가 네 개인 그래프로 INCONS의 역할을 확인한다. edge는 S→C(비용 1), S→D(5), C→D(3), D→G(5)이고,
                        heuristic은 <InlineMath math="h(S) = 4"/>, <InlineMath math="h(C) = 3"/>,{" "}
                        <InlineMath math="h(D) = 1"/>, <InlineMath math="h(G) = 0"/>으로 consistent하다.
                        최적 경로는 S → C → D → G, 비용은 9다. 스케줄은{" "}
                        <InlineMath math="\varepsilon = 2.5, 2, 1.5, 1"/>이다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th><InlineMath math="\varepsilon"/></th><th>{t("expand", "확장")}</th><th>{t("effect", "변화")}</th><th>{t("OPEN with keys", "OPEN과 key")}</th><th>INCONS</th></tr>
                </thead>
                <tbody>
                <tr><td>2.5</td><td>S</td><td><T en={<><InlineMath math="g(C) = 1"/>, <InlineMath math="g(D) = 5"/></>} ko={<><InlineMath math="g(C) = 1"/>, <InlineMath math="g(D) = 5"/></>}/></td><td>{t("D: 5 + 2.5 = 7.5, C: 1 + 7.5 = 8.5", "D: 5 + 2.5 = 7.5, C: 1 + 7.5 = 8.5")}</td><td>∅</td></tr>
                <tr><td>2.5</td><td>D</td><td><T en={<><InlineMath math="g(G) = 10"/></>} ko={<><InlineMath math="g(G) = 10"/></>}/></td><td>{t("C: 8.5, G: 10", "C: 8.5, G: 10")}</td><td>∅</td></tr>
                <tr><td>2.5</td><td>C</td><td><T en={<><InlineMath math="g(D)"/> drops from 5 to 4, but D is closed</>} ko={<><InlineMath math="g(D)"/>가 5에서 4로 줄지만 D는 닫혀 있음</>}/></td><td>G: 10</td><td>D</td></tr>
                <tr><td>2.5</td><td>{t("stop", "종료")}</td><td><T en={<><InlineMath math="g(G) = 10 \le 10"/>, publish</>} ko={<><InlineMath math="g(G) = 10 \le 10"/>, 발표</>}/></td><td>G: 10</td><td>D</td></tr>
                <tr><td>2</td><td>D</td><td><T en={<>reopened with key <InlineMath math="4 + 2 = 6"/>. <InlineMath math="g(G) = 9"/></>} ko={<>key <InlineMath math="4 + 2 = 6"/>으로 다시 열림. <InlineMath math="g(G) = 9"/></>}/></td><td>G: 9</td><td>∅</td></tr>
                <tr><td>2</td><td>{t("stop", "종료")}</td><td><T en={<><InlineMath math="g(G) = 9 \le 9"/>, publish</>} ko={<><InlineMath math="g(G) = 9 \le 9"/>, 발표</>}/></td><td>G: 9</td><td>∅</td></tr>
                <tr><td>1.5, 1</td><td>{t("none", "없음")}</td><td>{t("same path published", "같은 경로 발표")}</td><td>G: 9</td><td>∅</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The state D was expanded too early because the inflated heuristic favoured
                        it. Its improvement waited in INCONS and was processed in the next iteration
                        at the cost of one expansion. The four iterations use 4 expansions in total.
                        Four separate weighted A* searches would use 16.
                    </p>
                    <p>
                        After the first iteration the guarantee is{" "}
                        <InlineMath math="g(G) = 10 \le 2.5 \cdot 9"/>. The tighter bound uses the
                        states G in OPEN and D in INCONS: the denominator is{" "}
                        <InlineMath math="\min(10 + 0,\; 4 + 1) = 5"/>, so{" "}
                        <InlineMath math="\varepsilon' = \min(2.5, 10/5) = 2"/>. After the second
                        iteration only G remains, <InlineMath math="\varepsilon' = 9/9 = 1"/>, and
                        the last two iterations could have been skipped. The path read from the
                        parents after the first iteration is already S → C → D → G with true cost 9,
                        below the recorded <InlineMath math="g(G) = 10"/>, because the parent of D
                        had changed in the meantime.
                    </p>
                    <p>
                        <strong>Benchmark maps.</strong> The same comparison with the repository's
                        planner and the default schedule:
                    </p>
                </>}
                ko={<>
                    <p>
                        inflated heuristic 때문에 D가 너무 일찍 확장되었다. 이후에 줄어든 비용은 INCONS에서 기다리다가 다음 반복에서 확장
                        한 번으로 처리되었다. 네 번의 반복에서 확장은 모두 4번이다. weighted A*를 네 번 따로 돌리면 16번이다.
                    </p>
                    <p>
                        첫 반복이 끝났을 때 보장되는 것은 <InlineMath math="g(G) = 10 \le 2.5 \cdot 9"/>다. 더 좁은
                        한계는 OPEN의 G와 INCONS의 D로 계산한다. 분모가{" "}
                        <InlineMath math="\min(10 + 0,\; 4 + 1) = 5"/>이므로{" "}
                        <InlineMath math="\varepsilon' = \min(2.5, 10/5) = 2"/>다. 두 번째 반복 뒤에는 G만 남아{" "}
                        <InlineMath math="\varepsilon' = 9/9 = 1"/>이고, 마지막 두 반복은 생략할 수 있었다. 첫 반복 뒤에
                        부모를 따라 읽은 경로는 이미 S → C → D → G이고 실제 비용은 9로, 기록된{" "}
                        <InlineMath math="g(G) = 10"/>보다 작다. 그 사이에 D의 부모가 바뀌었기 때문이다.
                    </p>
                    <p>
                        <strong>벤치마크 맵.</strong> 저장소의 planner를 기본 스케줄로 실행하고 같은 방식으로 비교했다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("map", "맵")}</th><th><T en={<>ARA* expansions at <InlineMath math="\varepsilon = 2.5, 2, 1.5, 1"/></>} ko={<><InlineMath math="\varepsilon = 2.5, 2, 1.5, 1"/>에서 ARA* 확장</>}/></th><th>{t("ARA* total", "ARA* 합계")}</th><th>{t("four separate weighted A* runs", "따로 실행한 weighted A* 네 번")}</th><th>{t("A* alone", "A* 한 번")}</th></tr>
                </thead>
                <tbody>
                <tr><td>open01</td><td>19, 0, 0, 45</td><td>64</td><td>131</td><td>71</td></tr>
                <tr><td>maze01</td><td>25, 0, 0, 74</td><td>99</td><td>200</td><td>108</td></tr>
                <tr><td>clutter01</td><td>20, 0, 0, 46</td><td>66</td><td>133</td><td>69</td></tr>
                <tr><td>wastar_greedy01</td><td>15, 0, 3, 10</td><td>28</td><td>66</td><td>20</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The first path on maze01 is available after 25 expansions, about a quarter
                        of the 108 that A* needs, and it is already optimal on this map. The
                        remaining 74 expansions serve only to prove it. On wastar_greedy01 the costs
                        are 14.24, 14.24, 12.24, and 11.41, and the whole schedule expands 8 states
                        more than A*. ARA* is therefore worthwhile when an early path has value, and
                        not as a faster way to the optimum.
                    </p>
                </>}
                ko={<>
                    <p>
                        maze01에서는 25번 확장한 뒤 첫 경로가 나온다. A*에 필요한 108번의 약 4분의 1이고, 이 맵에서는 그 경로가 이미
                        최적이다. 나머지 74번의 확장은 최적임을 증명하는 데 쓰인다. wastar_greedy01에서는 비용이 14.24, 14.24,
                        12.24, 11.41로 줄어들고, 스케줄 전체의 확장은 A*보다 8번 많다. ARA*는 이른 경로가 쓸모 있을 때 가치가 있으며, 최적
                        경로를 더 빨리 얻는 방법은 아니다.
                    </p>
                </>}
            />

            <h2>{t("Assumptions and Parameter Choice", "가정과 파라미터 선택")}</h2>
            <T
                en={<>
                    <p>
                        <strong>The heuristic must be consistent.</strong> Step 3 uses consistency
                        between two arbitrary states, and admissibility alone does not provide it.
                        Since closed states are not expanded again within an iteration, an
                        inconsistent heuristic can leave a state closed with a cost above{" "}
                        <InlineMath math="\varepsilon\, g^*"/>. The octile and Euclidean distances
                        satisfy the condition on uniform grids and on costmaps whose step costs are
                        at least the step lengths.
                    </p>
                    <p>
                        <strong>The graph must not change.</strong> If an edge cost increases, some{" "}
                        <InlineMath math="g"/> values are too low, the inequality{" "}
                        <InlineMath math="g(s') \le v(s) + c(s, s')"/> no longer describes real
                        paths, and the bound is lost. Costs that change while the robot moves are
                        handled by AD*.
                    </p>
                    <p>
                        <strong>Choosing the schedule.</strong> The bound is often far from tight.
                        On 524 random grid problems, with <InlineMath math="\varepsilon"/> up to
                        2.5, the published cost never exceeded 1.31 times the optimum. A large{" "}
                        <InlineMath math="\varepsilon_0"/> is useful when obstacles rarely force a
                        detour. In front of a large concave obstacle the inflated search still has
                        to fill the pocket, and the first path arrives late whatever the value of{" "}
                        <InlineMath math="\varepsilon_0"/>. The step trades the number of
                        publications against the cost of rebuilding the queue, which is{" "}
                        <InlineMath math="O(|\text{OPEN} \cup \text{INCONS}|)"/> per iteration. A
                        deadline is implemented by checking the clock in the expansion loop and
                        returning the last published path. The implementation here limits the total
                        number of expansions instead.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>heuristic이 consistent해야 한다.</strong> 3단계는 임의의 두 상태 사이에서 consistency를
                        쓰며, admissibility만으로는 부족하다. 한 반복 안에서는 닫힌 상태를 다시 확장하지 않으므로, heuristic이
                        consistent하지 않으면 <InlineMath math="\varepsilon\, g^*"/>보다 큰 비용으로 닫힌 채 남는 상태가
                        생길 수 있다. octile 거리와 Euclidean 거리는 균일 grid에서 이 조건을 만족하고, 스텝 비용이 스텝 길이 이상인
                        costmap에서도 만족한다.
                    </p>
                    <p>
                        <strong>그래프가 변하지 않아야 한다.</strong> edge 비용이 오르면 일부 <InlineMath math="g"/> 값이
                        실제보다 작아진다. <InlineMath math="g(s') \le v(s) + c(s, s')"/>가 더는 실제 경로를 나타내지
                        않으므로 한계도 보장되지 않는다. 로봇이 움직이는 동안 비용이 바뀌는 문제는 AD*가 다룬다.
                    </p>
                    <p>
                        <strong>스케줄 선택.</strong> 실제 비용은 한계보다 훨씬 작을 때가 많다. 무작위 grid 문제 524개에서{" "}
                        <InlineMath math="\varepsilon"/>을 2.5까지 썼을 때 발표된 비용은 최적의 1.31배를 넘지 않았다. 큰{" "}
                        <InlineMath math="\varepsilon_0"/>는 장애물 때문에 돌아가는 일이 드문 맵에서 효과가 있다. 크고 오목한
                        장애물 앞에서는 inflated 탐색도 오목한 부분을 채워야 하므로, <InlineMath math="\varepsilon_0"/>와
                        상관없이 첫 경로가 늦게 나온다. step을 줄이면 발표 횟수가 늘지만, 반복마다 큐를 다시 만드는 비용{" "}
                        <InlineMath math="O(|\text{OPEN} \cup \text{INCONS}|)"/>이 든다. 마감 시간은 확장 루프에서
                        시계를 확인하고 마지막으로 발표한 경로를 반환하는 방식으로 구현한다. 여기 구현은 그 대신 전체 확장 횟수를 제한한다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    Play the sandbox to see the first red path appear and then get shorter as{" "}
                    <InlineMath math="\varepsilon"/> decreases. The counters show the expansions and
                    the path cost of each iteration. With the default{" "}
                    <InlineMath math="\varepsilon_0 = 2.5"/>, the four iterations expand 15, 0, 3, and
                    10 nodes, 28 in total, while running weighted A* from scratch for each ε expands
                    66. Raising <InlineMath math="\varepsilon_0"/> adds iterations, but on this map
                    the ARA* total stays at 28 and only the from-scratch total grows.
                </p>}
                ko={<p>
                    sandbox를 재생하면 첫 빨간 경로가 나온 뒤 <InlineMath math="\varepsilon"/>이
                    줄면서 경로가 짧아진다. 카운터는 반복마다 확장 수와 경로 비용을 보여 준다.
                    기본값 <InlineMath math="\varepsilon_0 = 2.5"/>에서 네 번의 반복은 각각 15, 0, 3,
                    10개를 확장해 모두 28개다. ε마다 weighted A*를 처음부터 돌리면 66개다.{" "}
                    <InlineMath math="\varepsilon_0"/>를 키우면 반복 횟수는 늘지만, 이 맵에서 ARA*의
                    합은 28개로 그대로이고 처음부터 돌리는 쪽의 합만 커진다.
                </p>}
            />
            <AraStarSandbox/>
            <TraceReplay algo="ara_star" maps={["wastar_greedy01", "maze01"]} label={t(
                "Traces recorded from the repository's ARA* demo on the benchmark maps. The path is replaced each time an iteration ends",
                "저장소의 ARA* demo를 벤치마크 맵에서 실행해 기록한 trace. 반복이 끝날 때마다 경로가 새로 그려진다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation follows the pseudocode: <code>improve_path</code> and the
                    ε-schedule loop work on one search state shared across iterations.
                </p>}
                ko={<p>
                    구현은 수도코드를 따른다. <code>improve_path</code>와 ε-스케줄 루프가 반복 간에
                    공유하는 탐색 상태 한 벌을 사용한다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/search/ara_star.py",
                            code: araPy,
                            href: `${REPO}/python/navigation/global_planning/search/ara_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/search/ara_star.cpp",
                            code: araCpp,
                            href: `${REPO}/cpp/src/global_planning/search/ara_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete ARA* implementation",
                    "ARA* 전체 구현",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    M. Likhachev, G. Gordon, S. Thrun,{" "}
                    <a href="https://www.cs.cmu.edu/~maxim/files/aranips03.pdf" target="_blank"
                       rel="noopener noreferrer">
                        <em>ARA*: Anytime A* with Provable Bounds on Sub-Optimality</em>
                    </a>,
                    Advances in Neural Information Processing Systems (NIPS), 2003.
                </li>
                <li>
                    I. Pohl,{" "}
                    <a href="https://doi.org/10.1016/0004-3702(70)90007-X" target="_blank"
                       rel="noopener noreferrer">
                        <em>Heuristic Search Viewed as Path Finding in a Graph</em>
                    </a>,
                    Artificial Intelligence, 1970.
                </li>
                <li>
                    E. A. Hansen, R. Zhou,{" "}
                    <a href="https://doi.org/10.1613/jair.2096" target="_blank"
                       rel="noopener noreferrer">
                        <em>Anytime Heuristic Search</em>
                    </a>,
                    Journal of Artificial Intelligence Research, 2007.
                </li>
            </ol>
        </>
    )
}

export default AraStar
