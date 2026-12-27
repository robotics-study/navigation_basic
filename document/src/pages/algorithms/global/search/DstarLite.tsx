import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import DStarLiteSandbox from "../../../../components/panels/global/dstar_lite/DStarLiteSandbox";
import BackwardField from "../../../../components/panels/global/dstar_lite/BackwardField";
import dstarPy from "../../../../../../python/navigation/global_planning/search/dstar_lite.py?raw";
import dstarCpp from "../../../../../../cpp/src/global_planning/search/dstar_lite.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 증명 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

const DstarLite = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    A*, Dijkstra, and BFS all assume the map is known and fixed. A real robot often
                    has only a partial map, and finds out while driving that the map is wrong.
                    D* Lite (Koenig &amp; Likhachev, 2002) is a widely used planner for this
                    situation. It builds on LPA*: instead of restarting, it repairs the previous
                    search, and it does so while the robot repeats move, sense, and replan.
                </p>}
                ko={<p>
                    A*, Dijkstra, BFS는 모두 지도가 알려져 있고 변하지 않는다고 가정한다. 실제
                    로봇은 지도를 일부만 아는 경우가 많고, 주행하다가 지도가 틀렸다는 것을 알게
                    된다. D* Lite(Koenig &amp; Likhachev, 2002)는 이런 상황에 널리 쓰이는
                    planner다. LPA*를 바탕으로 하며, 탐색을 처음부터 다시 하지 않고 이전 결과를
                    repair한다. 로봇이 move, sense, replan을 반복하는 동안 이 repair가 이어진다.
                </p>}
            />

            <h2>{t("Planning Without a Map", "지도 없이 계획하기")}</h2>
            <T
                en={<>
                    <p>
                        The robot knows only the grid's size, assumes every cell is free, and
                        carries a sensor that reveals true occupancy within a small radius. With
                        only this it must reach the goal. One option is to plan with A* on the
                        current belief, drive, and run A* again whenever the sensor contradicts the
                        belief. This works, but each discovery costs a full search.
                    </p>
                    <p>
                        A newly discovered wall invalidates only the part of the search that{" "}
                        <em>passed through it</em>. Most of the cost-to-goal values computed last
                        time are still correct. D* Lite keeps those values between replans.
                    </p>
                </>}
                ko={<>
                    <p>
                        로봇은 grid 크기만 알고 모든 셀이 비어 있다고 가정하며, 작은 반경 안의 실제
                        occupancy를 알려 주는 센서를 갖고 있다. 이 조건으로 goal에 도착해야 한다. 가장
                        단순한 방법은 현재 belief 지도로 A*를 돌려 주행하다가, 센서 값이 belief와
                        어긋날 때마다 A*를 다시 돌리는 것이다. 동작은 하지만 벽을 발견할 때마다
                        전체 탐색 비용이 든다.
                    </p>
                    <p>
                        새로 발견된 벽은 탐색 결과 중 <em>그 벽을 지나던 부분</em>만 무효화한다.
                        지난번에 계산한 goal까지의 비용은 대부분 여전히 옳다. D* Lite는 이 값들을
                        다음 replan까지 보존한다.
                    </p>
                </>}
            />

            <h2>{t("Backward Search and the g/rhs Pair", "Backward search와 g/rhs")}</h2>
            <T
                en={<>
                    <p>
                        D* Lite rests on two design choices.
                    </p>
                    <p>
                        <strong>Search backward, from the goal.</strong>{" "}
                        <InlineMath math="g(s)"/> estimates the cost from <InlineMath math="s"/>{" "}
                        <em>to the goal</em>, not from the start. The robot moves while the goal
                        stays fixed, so a cost-to-goal field remains valid after every robot step.
                        Only a newly discovered wall invalidates it:
                    </p>
                </>}
                ko={<>
                    <p>
                        D* Lite의 설계 선택은 두 가지다.
                    </p>
                    <p>
                        <strong>goal에서 backward로 탐색한다.</strong> <InlineMath math="g(s)"/>는{" "}
                        <InlineMath math="s"/>에서 <em>goal까지</em>의 비용 추정치다. 로봇은
                        움직이지만 goal은 고정되어 있으므로, goal까지의 비용 g는 로봇이 움직여도
                        그대로 유효하다. 새로 발견된 벽만 이 값을 무효로 만든다:
                    </p>
                </>}
            />
            <BackwardField/>
            <T
                en={<>
                    <p>
                        <strong>Keep two value functions.</strong> Alongside{" "}
                        <InlineMath math="g(s)"/> (the committed estimate), D* Lite maintains a
                        one-step lookahead:
                    </p>
                    <BlockMath math="rhs(s) \;=\; \min_{s' \in succ(s)}\bigl(c(s, s') + g(s')\bigr), \qquad rhs(\text{goal}) = 0"/>
                    <Terms items={[
                        ["g(s)", <>committed estimate of the cost <em>from <InlineMath math="s"/> to the goal</em> (the search runs backward, so g measures cost-to-goal, not cost-from-start)</>],
                        ["rhs(s)", <>one-step lookahead, the best cost through any successor, recomputed as soon as an edge changes; it is LPA*'s rhs measured toward the goal</>],
                        ["succ(s)", <>grid neighbors of <InlineMath math="s"/></>],
                        ["c(s, s')", "edge cost between neighbors (∞ once a wall is discovered)"],
                    ]}/>
                    <p>
                        A vertex is <em>consistent</em> when <InlineMath math="g(s) = rhs(s)"/>.
                        When a wall appears, the affected vertices' <InlineMath math="rhs"/>{" "}
                        changes immediately because it is a local minimum over neighbors. Those
                        vertices become inconsistent, and only inconsistent vertices enter the
                        queue. Vertices the wall does not affect keep <InlineMath math="g = rhs"/>{" "}
                        and are left alone.
                    </p>
                    <p>
                        <strong>The new term</strong> compared with LPA* is the scalar offset{" "}
                        <InlineMath math="k_m"/>. It accumulates the robot's movement, so queue keys
                        computed before a move remain comparable after it without recomputing the
                        whole queue.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>값 함수를 두 개 유지한다.</strong> 확정 추정치{" "}
                        <InlineMath math="g(s)"/>와 함께 one-step lookahead를 둔다:
                    </p>
                    <BlockMath math="rhs(s) \;=\; \min_{s' \in succ(s)}\bigl(c(s, s') + g(s')\bigr), \qquad rhs(\text{goal}) = 0"/>
                    <Terms items={[
                        ["g(s)", <><InlineMath math="s"/>에서 <em>goal까지</em> 비용의 확정 추정치 (탐색이 backward라 g는 시작부터가 아니라 goal까지의 비용이다)</>],
                        ["rhs(s)", <>one-step lookahead. successor를 거치는 최선 비용으로, edge가 바뀌면 즉시 다시 계산된다. LPA*의 rhs를 goal 방향으로 잰 것이다</>],
                        ["succ(s)", <><InlineMath math="s"/>의 grid 이웃들</>],
                        ["c(s, s')", "이웃 간 edge 비용 (벽이 발견되면 ∞)"],
                    ]}/>
                    <p>
                        <InlineMath math="g(s) = rhs(s)"/>인 vertex를 <em>consistent</em>하다고
                        한다. 벽이 나타나면 영향을 받은 vertex의 <InlineMath math="rhs"/>가 즉시
                        바뀐다. rhs가 이웃에 대한 local minimum이기 때문이다. 그 vertex들은
                        inconsistent가 되고, 큐에는 inconsistent한 vertex만 들어간다. 벽의 영향을
                        받지 않은 곳은 <InlineMath math="g = rhs"/>가 유지되므로 건드리지 않는다.
                    </p>
                    <p>
                        LPA*와 비교해 <strong>새로 추가된 항</strong>은 스칼라 offset{" "}
                        <InlineMath math="k_m"/>이다. 로봇의 이동량을 누적해 두면 이동 전에 계산한
                        key를 이동 후에도 비교할 수 있어, 큐 전체의 key를 다시 계산하지 않아도 된다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Complete and correct under the current belief</strong>: after each
                        repair, the greedy step follows a path that is optimal for everything the
                        robot knows so far.</li>
                    <li><strong>Incremental</strong>: repair cost scales with the size of the
                        affected region, not the map. If a discovery invalidates most of the search,
                        the cost is comparable to a full A*, or somewhat higher. Most discoveries
                        affect only a small neighborhood.</li>
                    <li><strong>Not globally optimal in hindsight</strong>: each step is optimal for
                        the belief at that moment, but the whole trajectory can be longer than the
                        shortest path on the true map. Without the map, the robot cannot be sure of
                        avoiding a trap.</li>
                    <li><strong>Memory</strong> <InlineMath math="O(V)"/> for{" "}
                        <InlineMath math="g/rhs"/>; the queue holds only inconsistent vertices.</li>
                </ul>}
                ko={<ul>
                    <li><strong>현재 belief 기준으로 complete하고 정확하다</strong>: repair가 끝난 뒤의
                        greedy 한 걸음은 로봇이 지금까지 아는 정보에 대해 최적인 경로를 따른다.</li>
                    <li><strong>Incremental</strong>: repair 비용은 지도 크기가 아니라 영향을 받은
                        영역의 크기를 따라간다. 탐색 결과 대부분을 무효화하는 발견이면 A*를 다시
                        돌리는 것과 비슷하거나 조금 더 든다. 대부분의 발견은 주변 일부에만 영향을
                        준다.</li>
                    <li><strong>사후적으로 global optimum은 아니다</strong>: 매 걸음은 그 시점의 belief에
                        대해 최적이지만, 전체 trajectory는 실제 지도의 최단 경로보다 길 수 있다. 지도를
                        모르면 막다른 곳을 피한다고 보장할 수 없다.</li>
                    <li><strong>메모리</strong>: <InlineMath math="g/rhs"/>에{" "}
                        <InlineMath math="O(V)"/>가 든다. 큐에는 inconsistent한 vertex만 들어간다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The state is the pair <InlineMath math="g/rhs"/>, a priority queue{" "}
                    <InlineMath math="U"/> of inconsistent vertices, and the offset{" "}
                    <InlineMath math="k_m"/>. There are three routines: a key that orders repairs,
                    a vertex update that detects inconsistency, and a best-first pass that restores
                    consistency as far as the robot needs it:
                </p>}
                ko={<p>
                    상태는 <InlineMath math="g/rhs"/> 쌍, inconsistent vertex를 담는 우선순위 큐{" "}
                    <InlineMath math="U"/>, 그리고 offset <InlineMath math="k_m"/>이다. 루틴은 세
                    개다. key가 repair 순서를 정하고, vertex 갱신이 inconsistency를 감지하고,
                    best-first 패스가 로봇의 값을 확정하는 데 필요한 만큼 consistency를 복원한다:
                </p>}
            />
            <Pseudocode code={`key(s) = [min(g[s], rhs[s]) + h(robot, s) + k_m,  min(g[s], rhs[s])]    # 1

update_vertex(u):                                                        # 2
    if u ≠ goal:  rhs[u] ← min over successors s' of (c(u, s') + g[s'])
    remove u from U
    if g[u] ≠ rhs[u]:  insert u into U with key(u)

compute_shortest_path():                                                 # 3
    while top_key(U) < key(robot)  or  rhs[robot] ≠ g[robot]:
        u ← pop_min(U)
        if popped key < key(u):  insert u into U with key(u)
        else if g[u] > rhs[u]:   g[u] ← rhs[u];  update_vertex(each pred of u)
        else:                    g[u] ← ∞;       update_vertex(u and each pred)

main:
    rhs[goal] ← 0;  insert goal;  sense();  compute_shortest_path()
    while robot ≠ goal:
        robot ← argmin over successors of (c + g)                        # 4
        sense()                                                          # 5
        if new walls found:
            k_m += h(robot at the last k_m update, robot)
            update_vertex(each vertex next to a new wall)
            compute_shortest_path()`}/>
            <T
                en={<ol>
                    <li>The key has the form of A*'s <InlineMath math="f"/>: the estimated total cost
                        through <InlineMath math="s"/>, with the heuristic measured to the{" "}
                        <em>robot</em>, the target of the backward search. Adding{" "}
                        <InlineMath math="k_m"/> keeps keys from before a move comparable.</li>
                    <li>Recompute the one-step lookahead. If it disagrees with{" "}
                        <InlineMath math="g"/>, the vertex is inconsistent and queues for repair;
                        if they agree, it leaves the queue.</li>
                    <li>Fix inconsistent vertices in key order until the robot's own value is
                        consistent and no smaller key remains in the queue. Vertices the robot does
                        not need stay unrepaired. If a popped key is out of date because the robot
                        moved, the vertex goes back into the queue with its current key. An
                        over-consistent vertex (<InlineMath math="g > rhs"/>) accepts the better
                        value; an under-consistent one is reset to <InlineMath math="\infty"/>{" "}
                        first so the raise can propagate.</li>
                    <li>Take one greedy step down the repaired cost field.</li>
                    <li>Sense. If the belief changed, increase <InlineMath math="k_m"/>, update the
                        vertices next to the new walls, and repair.</li>
                </ol>}
                ko={<ol>
                    <li>key는 A*의 <InlineMath math="f"/>와 같은 꼴이다. <InlineMath math="s"/>를
                        지나는 총 비용 추정치이고, heuristic은 backward search의 목적지인{" "}
                        <em>로봇</em>까지 잰다. 이동 전에 계산한 key와 비교할 수 있도록{" "}
                        <InlineMath math="k_m"/>을 더한다.</li>
                    <li>one-step lookahead를 다시 계산한다. <InlineMath math="g"/>와 다르면
                        inconsistent이므로 repair 대기열에 넣고, 같으면 큐에서 뺀다.</li>
                    <li>로봇 자신의 값이 consistent하고 그보다 작은 key가 큐에 남지 않을 때까지
                        inconsistent vertex를 key 순서로 고친다. 로봇에게 필요 없는 vertex는
                        repair하지 않은 채로 둔다. 로봇이 움직여서 꺼낸 key가 낡았으면 현재 key로 큐에
                        다시 넣는다. over-consistent
                        (<InlineMath math="g > rhs"/>)면 더 나은 값을 받아들이고,
                        under-consistent면 먼저 <InlineMath math="\infty"/>로 올려서 비용 증가가
                        전파되게 한다.</li>
                    <li>repair된 비용 g를 따라 greedy로 한 걸음 내려간다.</li>
                    <li>감지한다. belief가 바뀌었으면 <InlineMath math="k_m"/>을 늘리고, 새 벽에
                        인접한 vertex를 갱신하고, repair한다.</li>
                </ol>}
            />

            <h2>{t("Why Repair Is Cheap", "repair가 싼 이유")}</h2>
            <T
                en={<p>
                    Repair is cheap because of one invariant: <strong>the queue contains the
                    inconsistent vertices and nothing else</strong>. Consistency is local, so a new
                    wall directly affects only its neighbors. After that, the best-first pass
                    touches a vertex only if fixing another vertex changed its lookahead. Repair
                    work therefore follows the region the discovery influences, and the pass ends
                    early once the robot's own value is settled.
                </p>}
                ko={<p>
                    repair가 싼 것은 <strong>큐에 inconsistent vertex만 들어 있다</strong>는 불변식
                    덕분이다. consistency는 국소 성질이라 새 벽이 직접 영향을 주는 것은 그
                    이웃뿐이다. 그다음부터 best-first 패스는 어떤 vertex를 고친 결과로 lookahead가
                    바뀐 vertex만 건드린다. 따라서 repair 계산량은 발견이 영향을 준 영역을 따라가고, 로봇
                    자신의 값이 확정되면 패스가 일찍 끝난다.
                </p>}
            />
            <Proof title={t("Invariant (queue = inconsistent set)", "불변식 (큐 = inconsistent 집합)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Initially only the goal is inconsistent
                            (<InlineMath math="rhs = 0 \ne g = \infty"/>) and queued. Every
                            mutation of <InlineMath math="g"/> or <InlineMath math="rhs"/> passes
                            through <code>update_vertex</code>, which ends with:
                        </p>
                        <BlockMath math="u \in U \;\Longleftrightarrow\; g(u) \ne rhs(u)"/>
                        <Terms items={[
                            ["U", "the priority queue; it holds the inconsistent vertices and nothing else"],
                            ["g(u),\\ rhs(u)", <>committed estimate and one-step lookahead of the cost to the goal; when they are equal, <InlineMath math="u"/> is consistent</>],
                        ]}/>
                        <p>
                            When <InlineMath math="U"/> empties or the pass ends early, every
                            vertex on the robot's shortest path satisfies{" "}
                            <InlineMath math="g = rhs"/>. Substituting the definition of{" "}
                            <InlineMath math="rhs"/> gives the Bellman equation for the cost to the
                            goal, so the robot's <InlineMath math="g"/> is the shortest distance
                            under the current belief. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 처음에는 goal만 inconsistent
                            (<InlineMath math="rhs = 0 \ne g = \infty"/>)이고 큐에 있다.{" "}
                            <InlineMath math="g"/>나 <InlineMath math="rhs"/>의 모든 변경은{" "}
                            <code>update_vertex</code>를 거치고, 이 루틴은 끝날 때 다음을 복원한다:
                        </p>
                        <BlockMath math="u \in U \;\Longleftrightarrow\; g(u) \ne rhs(u)"/>
                        <Terms items={[
                            ["U", "priority queue. inconsistent한 vertex만 모두 들어 있다"],
                            ["g(u),\\ rhs(u)", <>goal까지 비용의 확정 추정치와 one-step lookahead. 같으면 <InlineMath math="u"/>는 consistent하다</>],
                        ]}/>
                        <p>
                            <InlineMath math="U"/>가 비거나 패스가 일찍 끝나면, 로봇의 최단 경로
                            위에 있는 모든 vertex에서 <InlineMath math="g = rhs"/>다. 여기에{" "}
                            <InlineMath math="rhs"/>의 정의를 대입하면 goal까지 비용에 대한 Bellman
                            방정식이 된다. 따라서 로봇의 <InlineMath math="g"/>는 현재 belief에서의
                            최단 거리다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>Demo</h2>
            <T
                en={<p>
                    In the sandbox, the walls you draw belong to the true map, which the robot
                    cannot see. They stay faint until the sensor finds them. The counter compares
                    D* Lite's total expansions with rerunning A* at every discovery. On the{" "}
                    <em>scattered</em> preset most discoveries leave the robot's route intact, and
                    D* Lite expands 59 nodes against 128 for A*. On <em>trap</em>, the C-shaped wall
                    invalidates much of the search, and D* Lite expands slightly more than A*, 284
                    against 272. A wider sensor finds walls earlier.
                </p>}
                ko={<p>
                    sandbox에서 그리는 벽은 로봇이 볼 수 없는 실제 지도다. 센서가 찾아내기
                    전까지는 흐릿하게 그려진다. 카운터는 D* Lite의 총 확장 수를, 벽을 발견할
                    때마다 A*를 처음부터 다시 돌렸을 때와 비교한다. <em>scattered</em>{" "}
                    preset에서는 대부분의 발견이 로봇의 경로에 영향을 주지 않아 D* Lite가 59개, A*
                    재실행이 128개를 확장한다. <em>trap</em>에서는 C자 벽이 탐색 결과의 상당
                    부분을 무효화해서 D* Lite가 284개로 A* 재실행의 272개보다 조금 많다. 센서 반경을
                    넓히면 벽을 더 일찍 발견한다.
                </p>}
            />
            <DStarLiteSandbox/>
            <TraceReplay algo="dstar_lite" maps={["dstar_trap01", "maze01"]} label={t(
                "Traces recorded from the repository's D* Lite demo on the benchmark maps. Walls appear when the sensor finds them, and repairs run between robot steps",
                "저장소의 D* Lite demo를 벤치마크 맵에서 실행해 기록한 trace. 센서가 찾은 벽이 나타나고, 로봇이 한 걸음씩 가는 사이에 repair가 일어난다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    Unlike Dijkstra and A*, D* Lite does not use the shared best-first core. It has
                    its own move→sense→repair loop, backward search, and g/rhs bookkeeping.
                </p>}
                ko={<p>
                    Dijkstra, A*와 달리 D* Lite는 공유 best-first 코어를 쓰지 않는다.
                    move→sense→repair 루프, backward search, g/rhs 관리를 따로 구현한다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/search/dstar_lite.py",
                            code: dstarPy,
                            href: `${REPO}/python/navigation/global_planning/search/dstar_lite.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/search/dstar_lite.cpp",
                            code: dstarCpp,
                            href: `${REPO}/cpp/src/global_planning/search/dstar_lite.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete D* Lite implementation",
                    "D* Lite 전체 구현",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    S. Koenig, M. Likhachev,{" "}
                    <a href="https://cdn.aaai.org/AAAI/2002/AAAI02-072.pdf" target="_blank"
                       rel="noopener noreferrer">
                        <em>D* Lite</em>
                    </a>,
                    AAAI Conference on Artificial Intelligence, 2002.
                </li>
                <li>
                    S. Koenig, M. Likhachev, D. Furcy,{" "}
                    <a href="https://doi.org/10.1016/j.artint.2003.12.001" target="_blank"
                       rel="noopener noreferrer">
                        <em>Lifelong Planning A*</em>
                    </a>,
                    Artificial Intelligence, 2004.
                </li>
                <li>
                    A. Stentz,{" "}
                    <a href="https://doi.org/10.1109/ROBOT.1994.351061" target="_blank"
                       rel="noopener noreferrer">
                        <em>Optimal and Efficient Path Planning for Partially-Known
                            Environments</em>
                    </a>,
                    IEEE International Conference on Robotics and Automation, 1994.
                </li>
            </ol>
        </>
    )
}

export default DstarLite
