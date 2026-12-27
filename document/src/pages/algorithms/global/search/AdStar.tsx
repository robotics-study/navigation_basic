import {T, useTr} from "../../../../libs/i18n";
import {InlineMath} from "../../../../components/math/Tex";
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
                        robot steps only when the plan is optimal for the current belief. When the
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
                        여기 구현에서는 로봇이 멈춰 있는 동안 ε을 1까지 줄이고, 계획이 현재 belief에
                        대해 최적일 때만 한 걸음 움직인다. 센서가 벽을 발견하면 ε을 다시 올려 임시
                        계획을 빨리 얻은 뒤 같은 방식으로 줄여 간다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Anytime</strong>: every published plan is{" "}
                        <InlineMath math="\varepsilon"/>-suboptimal for the current belief, with
                        the current ε as the bound.</li>
                    <li><strong>Incremental</strong>: a discovery triggers a local repair of the
                        g/rhs values instead of a restart, as in D* Lite.</li>
                    <li><strong>Belief-optimal motion</strong>: in this implementation the robot
                        steps only at <InlineMath math="\varepsilon = 1"/>, so each step is optimal
                        for the current belief, as in D* Lite. The difference is that a usable plan
                        exists <em>earlier</em>, before ε reaches 1.</li>
                    <li><strong>Cost</strong>: the worst case is still a full search. The ε schedule
                        adds the work of recomputing the keys of OPEN ∪ INCONS at each reopen.</li>
                </ul>}
                ko={<ul>
                    <li><strong>Anytime</strong>: 발표되는 모든 계획의 비용은 현재 belief에서의
                        최적 비용의 <InlineMath math="\varepsilon"/>배 이내다.</li>
                    <li><strong>Incremental</strong>: 벽을 발견하면 탐색을 다시 시작하지 않고 g/rhs
                        값을 국소적으로 repair한다. D* Lite와 같다.</li>
                    <li><strong>Belief-최적 이동</strong>: 여기 구현에서 로봇은{" "}
                        <InlineMath math="\varepsilon = 1"/>일 때만 움직이므로, D* Lite처럼 매
                        걸음이 현재 belief에 대해 최적이다. 차이는 ε이 1에 이르기 전에도 쓸 만한
                        계획을 <em>더 일찍</em> 갖는다는 점이다.</li>
                    <li><strong>비용</strong>: 최악의 경우는 여전히 전체 탐색이다. ε 스케줄 때문에
                        reopen마다 OPEN ∪ INCONS의 key를 다시 계산하는 일이 추가된다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    AD* keeps the backward g/rhs values, <InlineMath math="k_m"/>, and the
                    move–sense–repair loop of D* Lite. The key function, the vertex update, and the
                    outer loop change:
                </p>}
                ko={<p>
                    D* Lite의 backward g/rhs, <InlineMath math="k_m"/>, move–sense–repair 루프는
                    그대로 쓴다. key 함수와 vertex 갱신, 바깥 루프가 달라진다:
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
                    <li>Once the plan is optimal for the belief, work like D* Lite and take one greedy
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
                    <li>계획이 belief에 대해 최적이면 D* Lite처럼 비용 g를 따라 greedy로 한 걸음
                        움직인다.</li>
                    <li>벽을 발견하면 <InlineMath math="k_m"/>을 늘리고, 벽에 인접한 vertex를
                        갱신하고, ε을 <InlineMath math="\varepsilon_0"/>로 되돌려 임시 계획을 빨리
                        얻는다. 그다음 스케줄에 따라 ε을 다시 줄인다.</li>
                </ol>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The sandbox uses the same unknown maps as the D* Lite page. The robot starts with
                    an empty belief, so the very first plan costs the same for any{" "}
                    <InlineMath math="\varepsilon_0"/>, 15 expansions on the trap map. The difference
                    appears after a wall is found. When the robot meets the C-shaped wall on that
                    map, <InlineMath math="\varepsilon_0 = 2.5"/> gives a provisional plan after 52
                    expansions, while <InlineMath math="\varepsilon_0 = 1"/> needs 82 for its first
                    plan. The publication counter goes up each time a plan is issued, and every
                    discovery issues new ones.
                </p>}
                ko={<p>
                    sandbox는 D* Lite 페이지와 같은 모르는 지도를 쓴다. 출발할 때는 belief에 벽이
                    없으므로 맨 처음 계획은 <InlineMath math="\varepsilon_0"/>와 상관없이 같은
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
            </ol>
        </>
    )
}

export default AdStar
