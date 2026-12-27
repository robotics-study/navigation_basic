import {InlineMath} from "../../../../components/math/Tex";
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
