import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import AraStarSandbox from "../../../../components/panels/global/ara_star/AraStarSandbox";
import araPy from "../../../../../../python/navigation/global_planning/search/ara_star.py?raw";
import araCpp from "../../../../../../cpp/src/global_planning/search/ara_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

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
            <Proof title={t("Theorem (ε-suboptimality at publication)", "정리 (발표 시점의 ε-suboptimal성)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> <InlineMath math="h"/> is consistent, with{" "}
                            <InlineMath math="h(\text{goal}) = 0"/>. A state whose{" "}
                            <InlineMath math="g"/> dropped after its last expansion is in OPEN or in
                            INCONS, and the states in INCONS were expanded in this iteration.
                        </p>
                        <p>
                            <strong>Claim.</strong> Every state <InlineMath math="s"/> expanded in
                            this iteration has{" "}
                            <InlineMath math="g(s) \le \varepsilon\, g^*(s)"/> when it is expanded.
                            Assume this holds for the states expanded earlier. Take an optimal path
                            to <InlineMath math="s"/> and let <InlineMath math="s'"/> be its first
                            state in OPEN. The states before <InlineMath math="s'"/> either passed on
                            their current <InlineMath math="g"/> or were expanded in this iteration
                            within the bound, so{" "}
                            <InlineMath math="g(s') \le \varepsilon\, g^*(s')"/>. Since{" "}
                            <InlineMath math="s"/> has the smallest key,{" "}
                            <InlineMath math="g(s) + \varepsilon h(s) \le g(s') + \varepsilon h(s')"/>:
                        </p>
                        <BlockMath math="g(s) \;\le\; g(s') + \varepsilon\bigl(h(s') - h(s)\bigr) \;\overset{\text{consistent}}{\le}\; \varepsilon\bigl(g^*(s') + c^*(s', s)\bigr) \;=\; \varepsilon\, g^*(s)"/>
                        <Terms items={[
                            ["\\varepsilon", <>the current heuristic inflation (<InlineMath math="\varepsilon \ge 1"/>); the frontier is ordered by <InlineMath math="g + \varepsilon h"/></>],
                            ["g(s)", <>cost of the best path to <InlineMath math="s"/> found so far</>],
                            ["g^*(s)", <>optimal cost from the start to <InlineMath math="s"/></>],
                            ["h(s)", <>heuristic estimate from <InlineMath math="s"/> to the goal; consistency means <InlineMath math="h(s') \le c^*(s', s) + h(s)"/></>],
                            ["c^*(s', s)", <>optimal cost from <InlineMath math="s'"/> to <InlineMath math="s"/>, both on the same optimal path</>],
                        ]}/>
                        <p>
                            When <code>improve_path(ε)</code> stops,{" "}
                            <InlineMath math="g(\text{goal})"/> is no larger than any key in OPEN, so
                            the same argument applies with{" "}
                            <InlineMath math="s = \text{goal}"/>. The published path therefore costs at
                            most <InlineMath math="\varepsilon\, g^*(\text{goal}) = \varepsilon C^*"/>.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> <InlineMath math="h"/>는 consistent하고{" "}
                            <InlineMath math="h(\text{goal}) = 0"/>이다. 마지막 확장 이후{" "}
                            <InlineMath math="g"/>가 줄어든 상태는 OPEN이나 INCONS에 있고, INCONS에
                            있는 상태는 이번 반복에서 확장된 것이다.
                        </p>
                        <p>
                            <strong>주장.</strong> 이번 반복에서 확장되는 모든 상태{" "}
                            <InlineMath math="s"/>는 확장되는 시점에{" "}
                            <InlineMath math="g(s) \le \varepsilon\, g^*(s)"/>를 만족한다. 먼저 확장된
                            상태들은 이를 만족한다고 하자. <InlineMath math="s"/>까지의 최적 경로에서
                            OPEN에 있는 첫 상태를 <InlineMath math="s'"/>라 한다.{" "}
                            <InlineMath math="s'"/> 앞의 상태들은 현재의 <InlineMath math="g"/>를 이미
                            이웃에 전달했거나, 이번 반복에서 한계 안의 값으로 확장됐다. 그래서{" "}
                            <InlineMath math="g(s') \le \varepsilon\, g^*(s')"/>다.{" "}
                            <InlineMath math="s"/>의 key가 최소이므로{" "}
                            <InlineMath math="g(s) + \varepsilon h(s) \le g(s') + \varepsilon h(s')"/>이고,
                            이를 정리하면 다음과 같다:
                        </p>
                        <BlockMath math="g(s) \;\le\; g(s') + \varepsilon\bigl(h(s') - h(s)\bigr) \;\overset{\text{consistent}}{\le}\; \varepsilon\bigl(g^*(s') + c^*(s', s)\bigr) \;=\; \varepsilon\, g^*(s)"/>
                        <Terms items={[
                            ["\\varepsilon", <>현재의 heuristic inflation factor (<InlineMath math="\varepsilon \ge 1"/>). frontier는 <InlineMath math="g + \varepsilon h"/>로 정렬된다</>],
                            ["g(s)", <>지금까지 찾은 <InlineMath math="s"/>까지의 최선 경로 비용</>],
                            ["g^*(s)", <>시작점에서 <InlineMath math="s"/>까지의 최적 비용</>],
                            ["h(s)", <><InlineMath math="s"/>에서 goal까지의 heuristic 추정치. consistent하다는 것은 <InlineMath math="h(s') \le c^*(s', s) + h(s)"/>라는 뜻이다</>],
                            ["c^*(s', s)", <>같은 최적 경로 위에 있는 <InlineMath math="s'"/>에서 <InlineMath math="s"/>까지의 최적 비용</>],
                        ]}/>
                        <p>
                            <code>improve_path(ε)</code>가 멈출 때{" "}
                            <InlineMath math="g(\text{goal})"/>은 OPEN의 어떤 key보다도 크지 않으므로,{" "}
                            <InlineMath math="s = \text{goal}"/>로 두면 같은 논증이 성립한다. 따라서
                            발표한 경로의 비용은 최대{" "}
                            <InlineMath math="\varepsilon\, g^*(\text{goal}) = \varepsilon C^*"/>다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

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
