import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Proof from "../../../../components/Proof";
import ExampleGrid from "../../../../components/panels/global/ExampleGrid";
import {T, useTr} from "../../../../libs/i18n";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import LazyThetaSandbox from "../../../../components/panels/global/lazy_theta_star/LazyThetaSandbox";
import lazyPy from "../../../../../../python/navigation/global_planning/search/lazy_theta_star.py?raw";
import lazyCpp from "../../../../../../cpp/src/global_planning/search/lazy_theta_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const LazyThetaStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    On large maps Theta* spends most of its time on line-of-sight checks, not on the
                    priority queue. It runs one check per generated edge, and many of those edges lead
                    to nodes that are never expanded or that are reached again from another neighbor.
                    Lazy Theta* (Nash, Koenig &amp; Tovey, 2010) finds paths of similar length with far
                    fewer checks. It assumes line of sight first and verifies it later.
                </p>}
                ko={<p>
                    큰 맵에서 Theta*는 priority queue보다 line-of-sight 검사에 시간을 더 많이 쓴다.
                    생성되는 edge마다 한 번씩 검사하는데, 그중 상당수는 끝내 확장되지 않거나 다른
                    이웃에서 다시 생성되는 노드에 대한 것이다. Lazy Theta*(Nash, Koenig &amp; Tovey,
                    2010)는 경로 길이를 비슷하게 유지하면서 검사 횟수를 크게 줄인다. line of sight가
                    있다고 먼저 가정하고, 확인은 나중에 한다.
                </p>}
            />

            <h2>{t("Delayed Line-of-Sight Checks", "line-of-sight 검사를 확장 시점으로 미룬다")}</h2>
            <T
                en={<>
                    <p>
                        The problem is the one Theta* solves: a grid with blocked cells, a start and
                        a goal cell, and a short path whose consecutive cells see each other. What
                        changes is the amount of work. Let <InlineMath math="N_{\text{exp}}"/> be
                        the number of expanded nodes. Theta* tests every edge it generates towards a
                        node that is not yet closed, and each test walks over all cells between the
                        two ends:
                    </p>
                </>}
                ko={<>
                    <p>
                        푸는 문제는 Theta*와 같다. 막힌 셀이 있는 grid에서 시작 셀과 목표 셀이 주어지고, 이어진 두 셀이 서로 보이는 짧은 경로를
                        구한다. 달라지는 것은 계산량이다. 확장한 노드 수를 <InlineMath math="N_{\text{exp}}"/>라 하자.
                        Theta*는 아직 닫히지 않은 노드로 생성하는 edge를 모두 검사하고, 검사할 때마다 두 끝 사이의 셀을 전부 지나간다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{aligned} T_{\text{Theta*}} &\;\approx\; N_{\text{exp}}\,\bigl(c_{\text{queue}} + b\, c_{\text{los}}\bigr) \\ T_{\text{Lazy}} &\;\approx\; N_{\text{exp}}\,\bigl(c_{\text{queue}} + c_{\text{los}}\bigr) \end{aligned}"/>
            <Terms items={[
                ["T", t("approximate running time of the search", "탐색의 대략적인 실행 시간")],
                ["N_{\\text{exp}}", t("number of expanded nodes, assumed to be similar for the two planners", "확장한 노드 수. 두 planner에서 비슷하다고 가정한다")],
                ["b", t("average number of open neighbours generated per expansion, at most 8", "확장 한 번에 생성하는, 닫히지 않은 이웃의 평균 개수. 많아야 8이다")],
                ["c_{\\text{los}}", t("cost of one line-of-sight test, proportional to the distance between the two cells", "line-of-sight 검사 한 번의 비용. 두 셀 사이의 거리에 비례한다")],
                ["c_{\\text{queue}}", t("cost of the queue operations and the remaining work per expansion", "확장 한 번에 드는 큐 연산과 나머지 작업의 비용")],
            ]}/>
            <T
                en={<>
                    <p>
                        Parents in Theta* can lie far away, so <InlineMath math="c_{\text{los}}"/>{" "}
                        grows with the map, and the factor <InlineMath math="b"/> decides the
                        running time. The purpose of Lazy Theta* is to remove that factor.
                    </p>
                </>}
                ko={<>
                    <p>
                        Theta*의 부모는 멀리 떨어져 있을 수 있어서 맵이 커지면 <InlineMath math="c_{\text{los}}"/>도 커지고,
                        계수 <InlineMath math="b"/>가 실행 시간을 좌우한다. Lazy Theta*의 목적은 이 계수를 없애는 것이다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <p>
                        When Theta* generates a neighbor it has to choose between path 1 and path 2
                        right away, so it must check line of sight at that point. Lazy Theta* does not
                        check. It <em>always</em> records path 2 on the assumption that line of sight
                        holds, setting the parent to <InlineMath math="\text{parent}(s)"/>, where{" "}
                        <InlineMath math="s"/> is the vertex being expanded, and the cost to the
                        straight-line distance.
                    </p>
                    <p>
                        The check happens when a vertex is popped for expansion. In that step
                        (<code>set_vertex</code>) one line-of-sight query verifies the assumed parent. If
                        the view is blocked, the vertex is repaired: its parent becomes the expanded grid
                        neighbor that gives the lowest cost. Such a neighbor always exists, because the
                        node that generated the vertex is adjacent to it and already expanded. Nodes that
                        are generated but never expanded are never checked.
                    </p>
                </>}
                ko={<>
                    <p>
                        Theta*는 이웃을 생성할 때 path 1과 path 2 중 하나를 바로 정해야 하므로, line
                        of sight도 그때 검사해야 한다. Lazy Theta*는 이때 검사하지 않는다. line of
                        sight가 있다고 가정하고 <em>항상</em> path 2를 기록한다. 부모는 확장 중인 vertex <InlineMath math="s"/>의 부모{" "}
                        <InlineMath math="\text{parent}(s)"/>로,
                        비용은 직선거리로 둔다.
                    </p>
                    <p>
                        검사는 vertex를 확장하려고 꺼낼 때 한다. 이 단계(<code>set_vertex</code>)에서
                        line-of-sight query 한 번으로 가정했던 부모를 확인한다. 시야가 막혀 있으면
                        vertex를 수정한다. 이미 확장된 grid 이웃 중 비용이 가장 작아지는 것을 부모로
                        바꾼다. 이런 이웃은 항상 있다. 그 vertex를 생성한 노드가 바로 옆에 있고 이미
                        확장되었기 때문이다. 생성만 되고 확장되지 않은 노드는 검사하지 않는다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <p>
                        <strong>The effect on the keys.</strong> Write{" "}
                        <InlineMath math="p = \text{parent}(s)"/> and{" "}
                        <InlineMath math="g_{\text{T}}(s')"/> for the value Theta* would compute
                        from the same expansion. Lazy Theta* stores the path 2 value in every case.
                        Path 2 is never longer than path 1 by the lemma on the Theta* page, so
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>key에 미치는 영향.</strong> <InlineMath math="p = \text{parent}(s)"/>라 하고,
                        같은 확장에서 Theta*가 계산했을 값을 <InlineMath math="g_{\text{T}}(s')"/>라 하자. Lazy
                        Theta*는 언제나 path 2의 값을 저장한다. Theta* 페이지의 보조정리에 의해 path 2는 path 1보다 길지 않으므로
                        다음이 성립한다.
                    </p>
                </>}
            />
            <BlockMath math="g(p) + \lVert p - s' \rVert \;\le\; g_{\text{T}}(s') \;=\; \begin{cases} g(p) + \lVert p - s' \rVert & \text{if } p \text{ sees } s' \\ g(s) + c(s, s') & \text{otherwise} \end{cases}"/>
            <Terms items={[
                ["g(p) + \\lVert p - s' \\rVert", t("the value stored by Lazy Theta* without a test", "Lazy Theta*가 검사 없이 저장하는 값")],
                ["g_{\\text{T}}(s')", <T en={<><strong>new term:</strong> the value Theta* computes for the same neighbour <InlineMath math="s'"/> of the expanded node <InlineMath math="s"/></>} ko={<><strong>새로 추가된 항.</strong> 확장한 노드 <InlineMath math="s"/>의 같은 이웃 <InlineMath math="s'"/>에 대해 Theta*가 계산하는 값</>}/>],
                ["c(s, s')", <T en={<>grid edge cost, <InlineMath math="1"/> or <InlineMath math="\sqrt{2}"/></>} ko={<>grid edge 비용. <InlineMath math="1"/> 또는 <InlineMath math="\sqrt{2}"/></>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The stored value is an underestimate whenever the view is blocked. A node
                        behind an obstacle can therefore reach the front of the queue earlier than
                        it should. The repair corrects its <InlineMath math="g"/> but not its place
                        in the order, and this is the only source of differences between the two
                        planners.
                    </p>
                </>}
                ko={<>
                    <p>
                        시야가 막혀 있으면 저장된 값은 실제보다 작다. 그래서 장애물 뒤의 노드가 원래보다 일찍 큐의 맨 앞에 올 수 있다. 수정 단계는{" "}
                        <InlineMath math="g"/>를 바로잡지만 이미 정해진 순서는 되돌리지 않는다. 두 planner의 결과가 달라지는 원인은
                        이것 하나다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>One line-of-sight check per expansion</strong>, instead of up to
                        eight. The sandbox below counts both on the same problem.</li>
                    <li><strong>Path lengths are close to those of Theta*</strong>, but not always
                        identical. A repaired vertex is expanded right away with its increased cost
                        instead of being re-queued, so the expansion order can differ slightly. Either
                        planner may return the shorter path. In the recorded traces below, the cost is
                        the same on open01 and differs by 0.03% on maze01 (27.7566 vs 27.7478).</li>
                    <li><strong>Same asymptotic queue cost as A*</strong>. The savings come from
                        running the expensive geometric check fewer times.</li>
                </ul>}
                ko={<ul>
                    <li><strong>line-of-sight 검사는 확장마다 한 번</strong>이다. Theta*는 확장마다
                        최대 여덟 번 검사한다. 아래 sandbox에서 같은 문제를 풀 때의 두 횟수를 비교할
                        수 있다.</li>
                    <li><strong>경로 길이는 Theta*와 비슷하지만</strong> 항상 같지는 않다. 수정된
                        vertex는 비용이 커져도 큐에 다시 넣지 않고 바로 확장하므로, 확장 순서가 조금
                        달라질 수 있다. 어느 쪽 경로가 더 짧을지는 문제마다 다르다. 아래 trace에서는
                        open01의 비용이 같고, maze01은 0.03% 차이 난다(27.7566 vs 27.7478).</li>
                    <li>큐 연산의 <strong>점근 복잡도는 A*와 같다.</strong> 비싼 기하 검사의 횟수가
                        줄어드는 만큼 빨라진다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    Lazy Theta* changes Theta* in two places. The check is removed from relaxation, and a
                    verification step is added after the pop:
                </p>}
                ko={<p>
                    Theta*에서 두 군데가 바뀐다. relaxation에서 검사를 빼고, pop 다음에 확인 단계를
                    넣는다:
                </p>}
            />
            <Pseudocode code={`while OPEN is not empty:
    s ← pop_min(OPEN)
    p ← parent[s]
    if p ≠ s and not line_of_sight(p, s):                     # 1  (set_vertex)
        parent[s] ← cheapest expanded grid neighbor n of s    # 2
        g[s] ← g[n] + c(n, s)
    move s to CLOSED;  return path if s = goal
    for each neighbor s' of s not in CLOSED:
        candidate ← g[parent[s]] + euclidean(parent[s], s')   # 3  (no check!)
        if candidate < g[s']:
            g[s'] ← candidate;  parent[s'] ← parent[s]
            push s' with key g[s'] + h(s')`}/>
            <T
                en={<ol>
                    <li>The deferred check. Each expanded vertex gets one line-of-sight query, which
                        verifies the parent assumed at generation.</li>
                    <li>Repair if the check fails. The vertex adopts the expanded grid neighbor that
                        gives the lowest cost. Its cost rises to the correct value before it is expanded,
                        so the error does not propagate to its successors.</li>
                    <li>Generation runs no check and always uses path 2, straight to <InlineMath math="\text{parent}(s)"/>.
                        A node generated several times is still checked only once, and an unexpanded
                        node is never checked.</li>
                </ol>}
                ko={<ol>
                    <li>미뤄 둔 검사. 확장되는 vertex마다 line-of-sight query를 한 번 해서, 생성할 때
                        가정했던 부모를 확인한다.</li>
                    <li>검사에 실패하면 수정한다. 이미 확장된 grid 이웃 중 비용이 가장 작아지는 것을
                        부모로 삼는다. vertex의 비용이 확장 전에 올바른 값으로 올라가므로, 잘못된
                        가정이 다음 노드로 퍼지지 않는다.</li>
                    <li>생성할 때는 검사 없이 항상 path 2로 <InlineMath math="\text{parent}(s)"/>에 잇는다. 여러 번 생성된 노드도
                        검사는 한 번만 하고, 확장되지 않은 노드는 아예 검사하지 않는다.</li>
                </ol>}
            />

            <h2>{t("Why the Returned Path Is Valid", "반환된 경로가 유효한 이유")}</h2>
            <T
                en={<>
                    <p>
                        Parents are assumed and not checked at generation, so it has to be shown
                        that no invalid segment survives in the result.
                    </p>
                </>}
                ko={<>
                    <p>
                        생성할 때는 부모를 가정만 하고 검사하지 않는다. 따라서 결과에 유효하지 않은 구간이 남지 않는다는 것을 확인해야 한다.
                    </p>
                </>}
            />
            <Proof title={t("Theorem (every segment is free, and a path is found if one exists)", "정리 (모든 구간이 free이고, 경로가 있으면 반드시 찾는다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Invariant.</strong> For every closed node <InlineMath math="s"/>{" "}
                            other than the start, <InlineMath math="\text{parent}(s)"/> is closed, sees{" "}
                            <InlineMath math="s"/>, and satisfies{" "}
                            <InlineMath math="g(s) = g(\text{parent}(s)) + \lVert \text{parent}(s) - s \rVert"/>.
                        </p>
                        <p>
                            Suppose the invariant holds before <InlineMath math="s"/> is popped. The
                            node <InlineMath math="s"/> was generated by an expansion of some neighbour{" "}
                            <InlineMath math="n"/>, which set the parent of <InlineMath math="s"/> to{" "}
                            <InlineMath math="\text{parent}(n)"/>, or to the start itself if{" "}
                            <InlineMath math="n"/> is the start. That parent is closed. If the
                            line-of-sight test succeeds, the invariant holds for <InlineMath math="s"/>{" "}
                            with the stored value. If it fails, the repair chooses among the closed grid
                            neighbours of <InlineMath math="s"/>. This set contains{" "}
                            <InlineMath math="n"/>, so it is not empty. A legal grid step is always
                            visible under the supercover test, because both use the same corner rule,
                            and its cost equals the Euclidean distance. The invariant holds again. A
                            closed node is never modified, so it continues to hold.
                        </p>
                        <p>
                            <strong>Validity.</strong> The goal is returned when it is closed. Following
                            the parents from it gives closed nodes whose consecutive pairs see each
                            other, and <InlineMath math="g"/> is the exact length of this path.
                        </p>
                        <p>
                            <strong>Completeness.</strong> Every neighbour of a closed node is generated
                            or already closed. If the queue empties without reaching the goal, all cells
                            connected to the start by grid steps are closed and the goal is not among
                            them. Otherwise the goal is popped after at most as many expansions as there
                            are free cells. An any-angle path that satisfies the supercover test implies
                            a connected chain of free cells, so no solvable problem is reported as
                            unsolvable. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>불변식.</strong> 시작점이 아닌 모든 닫힌 노드 <InlineMath math="s"/>에 대해,{" "}
                            <InlineMath math="\text{parent}(s)"/>는 닫혀 있고 <InlineMath math="s"/>를 볼 수 있으며{" "}
                            <InlineMath math="g(s) = g(\text{parent}(s)) + \lVert \text{parent}(s) - s \rVert"/>다.
                        </p>
                        <p>
                            <InlineMath math="s"/>를 꺼내기 전까지 불변식이 성립한다고 하자. <InlineMath math="s"/>는 어떤 이웃{" "}
                            <InlineMath math="n"/>을 확장할 때 생성되었고, 그때 부모가{" "}
                            <InlineMath math="\text{parent}(n)"/>으로 정해졌다. <InlineMath math="n"/>이 시작점이면
                            부모는 시작점이다. 이 부모는 닫혀 있다. line-of-sight 검사를 통과하면 저장된 값 그대로{" "}
                            <InlineMath math="s"/>에서 불변식이 성립한다. 통과하지 못하면 <InlineMath math="s"/>의 닫힌 grid
                            이웃 중에서 부모를 고른다. 이 집합에는 <InlineMath math="n"/>이 들어 있으므로 비어 있지 않다. supercover
                            검사와 이동 규칙은 같은 corner 규칙을 쓰므로 가능한 grid 스텝은 언제나 검사를 통과하고, 그 비용은 Euclidean 거리와
                            같다. 따라서 불변식이 다시 성립한다. 닫힌 노드는 바뀌지 않으므로 이후에도 유지된다.
                        </p>
                        <p>
                            <strong>유효성.</strong> 목표는 닫힐 때 반환된다. 목표에서 부모를 따라가면 서로 보이는 닫힌 노드들이 이어지고,{" "}
                            <InlineMath math="g"/>는 이 경로의 정확한 길이다.
                        </p>
                        <p>
                            <strong>완전성.</strong> 닫힌 노드의 이웃은 모두 생성되었거나 이미 닫혀 있다. 목표에 닿지 못하고 큐가 비면 시작점에서
                            grid 스텝으로 갈 수 있는 셀이 모두 닫혔고 그중에 목표가 없다는 뜻이다. 그렇지 않으면 많아야 free 셀의 수만큼 확장한 뒤
                            목표가 꺼내진다. supercover 검사를 통과하는 any-angle path가 있으면 연결된 free 셀의 사슬도 있으므로, 풀 수
                            있는 문제를 풀 수 없다고 보고하는 일은 없다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("When the Lazy Variant Differs", "Theta*와 결과가 달라지는 경우")}</h2>
            <T
                en={<>
                    <p>
                        The following map is the one used on the Theta* page, with the goal moved to
                        (1, 0). The straight line from the start (2, 4) to the goal is free and has
                        length <InlineMath math="\sqrt{17} = 4.123"/>. Theta* finds it and Lazy
                        Theta* does not.
                    </p>
                </>}
                ko={<>
                    <p>
                        Theta* 페이지에서 쓴 지도에서 목표만 (1, 0)으로 옮긴다. 시작점 (2, 4)에서 목표까지의 직선은 막혀 있지 않고 길이는{" "}
                        <InlineMath math="\sqrt{17} = 4.123"/>이다. Theta*는 이 직선을 찾지만 Lazy Theta*는 찾지
                        못한다.
                    </p>
                </>}
            />
            <ExampleGrid
                rows={[".....", "...#.", "....."]} start={[2, 4]} goal={[1, 0]}
                polylines={[
                    {points: [[4.5, 2.5], [2.5, 2.5], [0.5, 1.5]], tone: "path", label: t("Lazy Theta*, 4.236", "Lazy Theta*, 4.236")},
                    {points: [[4.5, 2.5], [0.5, 1.5]], tone: "accent", dashed: true, label: t("Theta*, 4.123", "Theta*, 4.123")},
                ]}
                caption={t("Same map and endpoints, two results", "지도와 양 끝점은 같고 결과는 다르다")}/>
            <T
                en={<>
                    <p>
                        Both planners first expand (2, 4), (2, 3), and (2, 2), and (2, 2) has parent
                        (2, 4). The table shows the queue entries that matter after the third
                        expansion.
                    </p>
                </>}
                ko={<>
                    <p>
                        두 planner 모두 (2, 4), (2, 3), (2, 2)를 차례로 확장하고, (2, 2)의 부모는 (2, 4)다. 세 번째 확장
                        뒤에 결과를 좌우하는 큐 항목은 다음과 같다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("cell", "셀")}</th><th><T en={<>Theta*: parent, <InlineMath math="g"/>, <InlineMath math="f"/></>} ko={<>Theta*: 부모, <InlineMath math="g"/>, <InlineMath math="f"/></>}/></th><th><T en={<>Lazy Theta*: parent, <InlineMath math="g"/>, <InlineMath math="f"/></>} ko={<>Lazy Theta*: 부모, <InlineMath math="g"/>, <InlineMath math="f"/></>}/></th></tr>
                </thead>
                <tbody>
                <tr><td>(1,1)</td><td>(2,2), 3.414, 4.414</td><td>{t("(2,4), 3.162, 4.162 (not visible)", "(2,4), 3.162, 4.162 (보이지 않음)")}</td></tr>
                <tr><td>(1,2)</td><td>(2,2), 3.000, 5.000</td><td>{t("(2,4), 2.236, 4.236 (not visible)", "(2,4), 2.236, 4.236 (보이지 않음)")}</td></tr>
                <tr><td>(2,1)</td><td>(2,4), 3.000, 4.414</td><td>(2,4), 3.000, 4.414</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <ol>
                        <li>
                            <strong>Theta</strong>* pops (2, 1), which was generated before (1, 1)
                            and has the same key. The goal is adjacent to it and visible from its
                            parent (2, 4), so the goal receives <InlineMath math="g = \sqrt{17}"/>{" "}
                            and is popped next. Five nodes are expanded.
                        </li>
                        <li>
                            <strong>Lazy Theta</strong>* pops (1, 1) first, because its assumed key
                            4.162 is the smallest. The test against (2, 4) fails, and the repair
                            sets the parent to (2, 2) and <InlineMath math="g = 3.414"/>. The
                            corrected key is 4.414, no longer the smallest, but the node is expanded
                            at once. The goal is generated with the parent (2, 2) and{" "}
                            <InlineMath math="g = 2 + \sqrt{5} = 4.236"/>.
                        </li>
                        <li>
                            The next pop is (1, 2), which is also repaired, and then the goal at
                            4.236. The cell (2, 1), with key 4.414, would have offered the goal the
                            parent (2, 4). It is still in the queue when the search ends. Six nodes
                            are expanded.
                        </li>
                    </ol>
                </>}
                ko={<>
                    <ol>
                        <li>
                            <strong>Theta</strong>*는 (2, 1)을 꺼낸다. (1, 1)과 key가 같지만 먼저 생성되었다. 목표는 (2,
                            1)의 이웃이고 부모 (2, 4)에서 보이므로 <InlineMath math="g = \sqrt{17}"/>을 받아 다음에
                            꺼내진다. 노드 5개를 확장한다.
                        </li>
                        <li>
                            <strong>Lazy Theta</strong>*는 (1, 1)을 먼저 꺼낸다. 가정한 key 4.162가 가장 작기 때문이다.
                            (2, 4)와의 검사에 실패하고, 수정 단계에서 부모가 (2, 2), <InlineMath math="g = 3.414"/>가
                            된다. 바로잡은 key는 4.414로 더는 가장 작지 않지만 노드는 곧바로 확장된다. 목표는 부모 (2, 2)와{" "}
                            <InlineMath math="g = 2 + \sqrt{5} = 4.236"/>으로 생성된다.
                        </li>
                        <li>
                            다음으로 (1, 2)를 꺼내 역시 수정하고, 이어서 목표를 4.236으로 꺼낸다. (2, 1)을 확장했다면 목표의 부모로 (2,
                            4)를 제안했겠지만, key가 4.414여서 탐색이 끝날 때까지 큐에 남아 있다. 노드 6개를 확장한다.
                        </li>
                    </ol>
                </>}
            />
            <T
                en={<>
                    <p>
                        A second loss is possible at the repair itself. Only path 1 candidates from
                        closed grid neighbours are considered. If the optimistic value had replaced
                        an earlier and valid path 2 value with a different parent, that parent is
                        not recovered.
                    </p>
                    <p>
                        The differences go both ways. Among 141,139 random small maps with 3–6 rows,
                        5–9 columns, and 1–5 blocked cells, Lazy Theta* returned a longer path than
                        Theta* in 1,987 cases and a shorter one in 1,088. An example of the second
                        kind is a map with 4 rows and 5 columns, (0, 3) blocked, start (0, 4), and
                        goal (3, 1), where the costs are 4.472 for Lazy Theta* and 4.606 for Theta*.
                    </p>
                </>}
                ko={<>
                    <p>
                        수정 단계 자체에서도 손실이 생길 수 있다. 이때는 닫힌 grid 이웃을 지나는 path 1만 후보로 삼는다. 앞서 다른 부모로 얻은
                        유효한 path 2 값을 낙관적인 값이 덮어썼다면, 그 부모는 복구되지 않는다.
                    </p>
                    <p>
                        차이는 양쪽으로 난다. 3–6행, 5–9열에 막힌 셀이 1–5개인 무작위 지도 141,139개 가운데 Lazy Theta*의 경로가
                        Theta*보다 긴 경우는 1,987개, 짧은 경우는 1,088개였다. 짧은 예로는 (0, 3)이 막힌 4행 5열 지도에서 시작이 (0,
                        4), 목표가 (3, 1)인 경우가 있다. 비용은 Lazy Theta*가 4.472, Theta*가 4.606이다.
                    </p>
                </>}
            />

            <h2>{t("Line-of-Sight Checks Counted", "line-of-sight 검사 횟수")}</h2>
            <T
                en={<>
                    <p>
                        The counts below come from the repository's Python planners on the benchmark
                        maps in their default configuration.
                    </p>
                </>}
                ko={<>
                    <p>
                        저장소의 Python planner를 벤치마크 맵에서 기본 설정으로 실행하고 센 횟수다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("map", "맵")}</th><th>{t("Theta* checks", "Theta* 검사")}</th><th>{t("Lazy Theta* checks", "Lazy Theta* 검사")}</th><th>{t("ratio", "비율")}</th></tr>
                </thead>
                <tbody>
                <tr><td>open01</td><td>291</td><td>56</td><td>5.2</td></tr>
                <tr><td>maze01</td><td>367</td><td>104</td><td>3.5</td></tr>
                <tr><td>clutter01</td><td>271</td><td>69</td><td>3.9</td></tr>
                <tr><td>dstar_trap01</td><td>523</td><td>137</td><td>3.8</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        Lazy Theta* performs one check per expansion except for the start. On open01
                        it expands 57 nodes and performs 56 checks. The ratio is the quantity{" "}
                        <InlineMath math="b"/> of the cost model. It stays below 8 because closed
                        neighbours are not generated again and cells next to walls have fewer free
                        neighbours. In three dimensions a cell has 26 neighbours, and the saving
                        grows accordingly. That is the setting for which Nash et al. (2010) proposed
                        the method.
                    </p>
                </>}
                ko={<>
                    <p>
                        Lazy Theta*는 시작점을 뺀 확장마다 한 번 검사한다. open01에서는 57개를 확장하고 56번 검사한다. 비율은 앞의 비용
                        모형에 나온 <InlineMath math="b"/>에 해당한다. 닫힌 이웃은 다시 생성하지 않고 벽 옆의 셀은 free 이웃이 적으므로
                        8보다 작다. 3차원에서는 셀의 이웃이 26개라서 절약되는 양이 더 크다. Nash et al.(2010)이 이 방법을 제안한 것도
                        3차원 문제를 위해서였다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    Switch between the two planners on the map with scattered obstacles. The path costs are close, but the
                    number of LOS checks drops to a fraction. Erase some obstacles and compare again. The
                    gap is larger on open maps, where each expansion of Theta* has more neighbors to
                    check.
                </p>}
                ko={<p>
                    장애물이 흩어진 맵에서 두 planner를 번갈아 켤 수 있다. 경로 비용은 비슷하지만 LOS 검사 횟수는
                    몇 분의 일로 줄어든다. 장애물을 지우고 다시 비교할 수 있다. 트인 맵일수록 Theta*가
                    확장마다 검사할 이웃이 많아서 차이가 더 커진다.
                </p>}
            />
            <LazyThetaSandbox/>
            <TraceReplay algo="lazy_theta_star" maps={["open01", "maze01"]} label={t(
                "Traces recorded from the repository's Lazy Theta* demo. A repair event appears when the assumed parent fails the check",
                "저장소의 Lazy Theta* demo를 실행해 기록한 trace. 가정했던 부모가 검사에 실패하면 수정 이벤트가 나타난다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation follows Theta* except for the deferred check:{" "}
                    <code>set_vertex</code> runs right after the pop, and relaxation always uses
                    path 2.
                </p>}
                ko={<p>
                    구현은 미뤄 둔 검사만 빼면 Theta*와 같다. pop 직후에 <code>set_vertex</code>를
                    실행하고, relaxation에서는 항상 path 2를 쓴다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/search/lazy_theta_star.py",
                            code: lazyPy,
                            href: `${REPO}/python/navigation/global_planning/search/lazy_theta_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/search/lazy_theta_star.cpp",
                            code: lazyCpp,
                            href: `${REPO}/cpp/src/global_planning/search/lazy_theta_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete Lazy Theta* implementation",
                    "Lazy Theta* 전체 구현",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    A. Nash, S. Koenig, C. Tovey,{" "}
                    <a href="https://doi.org/10.1609/aaai.v24i1.7566" target="_blank"
                       rel="noopener noreferrer">
                        <em>Lazy Theta*: Any-Angle Path Planning and Path Length Analysis in
                            3D</em>
                    </a>,
                    AAAI Conference on Artificial Intelligence, 2010.
                </li>
                <li>
                    K. Daniel, A. Nash, S. Koenig, A. Felner,{" "}
                    <a href="https://doi.org/10.1613/jair.2994" target="_blank"
                       rel="noopener noreferrer">
                        <em>Theta*: Any-Angle Path Planning on Grids</em>
                    </a>,
                    Journal of Artificial Intelligence Research, 2010.
                </li>
            </ol>
        </>
    )
}

export default LazyThetaStar
