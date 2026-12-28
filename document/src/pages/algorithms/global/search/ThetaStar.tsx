import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import ExampleGrid from "../../../../components/panels/global/ExampleGrid";
import Proof from "../../../../components/Proof";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import ThetaStarSandbox from "../../../../components/panels/global/theta_star/ThetaStarSandbox";
import SupercoverLos from "../../../../components/panels/global/theta_star/SupercoverLos";
import thetaPy from "../../../../../../python/navigation/global_planning/search/theta_star.py?raw";
import thetaCpp from "../../../../../../cpp/src/global_planning/search/theta_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const ThetaStar = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    The planners so far return paths made of grid edges, so they can only move
                    horizontally, vertically, or at 45°. Real robots are not limited to eight
                    directions. Theta* (Nash, Daniel, Koenig &amp; Felner, 2007) keeps the search
                    structure of A* but lets a path segment run <em>straight across</em> the grid
                    whenever there is line of sight. It is a representative any-angle planning
                    algorithm.
                </p>}
                ko={<p>
                    지금까지 본 planner의 경로는 모두 grid edge로 이루어진다. 수평, 수직, 45°
                    방향으로만 움직일 수 있다는 뜻이다. 실제 로봇은 여덟 방향에 묶여 있지 않다.
                    Theta*(Nash, Daniel, Koenig &amp; Felner, 2007)는 A*의 탐색 구조를 유지하면서,
                    line of sight가 있으면 경로가 grid를 <em>직선으로 가로지르게</em> 한다. 대표적인
                    any-angle planning 알고리즘이다.
                </p>}
            />

            <h2>{t("Grid-Constrained Paths Are Longer", "grid 경로가 실제 최단 경로보다 긴 이유")}</h2>
            <T
                en={<>
                    <p>
                        The map is the same grid as before, but the path may leave the grid edges.
                        An <em>any-angle path</em> is a sequence of free cells in which every
                        consecutive pair has <em>line of sight</em>: the straight segment between
                        the two cell centres stays in free space. Its cost is the total Euclidean
                        length of the segments. Given a start and a goal cell, a short any-angle
                        path is sought.
                    </p>
                    <p>
                        A* restricted to grid edges solves a different problem, and the loss can be
                        computed exactly in open space. Let the goal lie at distance{" "}
                        <InlineMath math="\ell"/> in a direction that makes the angle{" "}
                        <InlineMath math="\varphi \in [0, \pi/4]"/> with the nearest axis. The
                        offsets are <InlineMath math="\ell\cos\varphi"/> and{" "}
                        <InlineMath math="\ell\sin\varphi"/>. The grid path makes{" "}
                        <InlineMath math="\ell\sin\varphi"/> diagonal moves and{" "}
                        <InlineMath math="\ell(\cos\varphi - \sin\varphi)"/> straight moves, so its
                        length relative to the straight line is
                    </p>
                </>}
                ko={<>
                    <p>
                        지도는 앞에서 쓰던 grid 그대로지만 경로가 grid edge를 벗어날 수 있다. 이어진 두 셀 사이에 항상 <em>line of
                        sight</em>가 있는 free 셀의 나열을 <em>any-angle path</em>라 한다. line of sight가 있다는
                        것은 두 셀의 중심을 잇는 선분이 free space 안에 있다는 뜻이다. 경로의 비용은 각 구간의 Euclidean 길이를 더한
                        값이다. 시작 셀과 목표 셀이 주어질 때 짧은 any-angle path를 구한다.
                    </p>
                    <p>
                        grid edge만 쓰는 A*가 푸는 것은 다른 문제다. 장애물이 없으면 그 손실을 정확히 계산할 수 있다. 목표가 거리{" "}
                        <InlineMath math="\ell"/>만큼 떨어져 있고 가장 가까운 축과 이루는 각이{" "}
                        <InlineMath math="\varphi \in [0, \pi/4]"/>라 하자. 두 축 방향의 거리는{" "}
                        <InlineMath math="\ell\cos\varphi"/>와 <InlineMath math="\ell\sin\varphi"/>다.
                        grid 경로는 대각으로 <InlineMath math="\ell\sin\varphi"/>번, 직선으로{" "}
                        <InlineMath math="\ell(\cos\varphi - \sin\varphi)"/>번 움직이므로 직선거리에 대한 비율은 다음과
                        같다.
                    </p>
                </>}
            />
            <BlockMath math="\frac{L_{\text{grid}}}{\ell} \;=\; (\cos\varphi - \sin\varphi) + \sqrt{2}\,\sin\varphi \;=\; \frac{\cos(\varphi - \pi/8)}{\cos(\pi/8)} \;\le\; \frac{1}{\cos(\pi/8)} \;\approx\; 1.082"/>
            <Terms items={[
                ["L_{\\text{grid}}", t("length of the shortest 8-connected path, in cells", "가장 짧은 8-connected 경로의 길이 (셀 단위)")],
                ["\\ell", t("straight-line distance between start and goal", "시작과 목표 사이의 직선거리")],
                ["\\varphi", t("direction of the goal measured from the nearest grid axis", "가장 가까운 grid 축에서 잰 목표의 방향")],
                ["\\pi/8", <T en={<>the second equality uses <InlineMath math="\sqrt{2} - 1 = \tan(\pi/8)"/>. The maximum is at <InlineMath math="\varphi = \pi/8 = 22.5°"/></>} ko={<>두 번째 등호는 <InlineMath math="\sqrt{2} - 1 = \tan(\pi/8)"/>에서 나온다. 최댓값은 <InlineMath math="\varphi = \pi/8 = 22.5°"/>일 때다</>}/>],
            ]}/>
            <T
                en={<>
                    <p>
                        The excess is zero along the axes and diagonals and reaches 8.2% between
                        them. For an offset of 2 rows and 5 columns
                        (<InlineMath math="\varphi = 21.8°"/>) the grid path has length{" "}
                        <InlineMath math="3 + 2\sqrt{2} = 5.828"/> and the straight line{" "}
                        <InlineMath math="\sqrt{29} = 5.385"/>, a ratio of 1.082. Refining the grid
                        does not help, because the ratio does not depend on the cell size.
                    </p>
                    <p>
                        Smoothing the A* path afterwards removes many of the unnecessary turns. The
                        smoother sees only the one path that A* returned, however, and that path was
                        selected by grid length. Another path around the other side of an obstacle
                        may be longer on the grid and shorter once straightened.
                    </p>
                </>}
                ko={<>
                    <p>
                        초과분은 축 방향과 대각 방향에서 0이고 그 사이에서 8.2%까지 커진다. 2행 5열 떨어진
                        경우(<InlineMath math="\varphi = 21.8°"/>) grid 경로의 길이는{" "}
                        <InlineMath math="3 + 2\sqrt{2} = 5.828"/>, 직선은{" "}
                        <InlineMath math="\sqrt{29} = 5.385"/>로 비율이 1.082다. 이 비율은 셀 크기와 관계가 없으므로
                        grid를 잘게 나누어도 줄어들지 않는다.
                    </p>
                    <p>
                        A* 경로를 나중에 smoothing 하면 불필요한 회전을 많이 없앨 수 있다. 하지만 smoother는 A*가 반환한 경로 하나만
                        보고, 그 경로는 grid 길이를 기준으로 고른 것이다. 장애물의 반대쪽으로 도는 경로가 grid에서는 더 길어도 곧게 펴면 더 짧을 수
                        있다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <p>
                        Theta* smooths <em>during</em> the search instead. When expanding{" "}
                        <InlineMath math="s"/>, it considers two possible parents for each neighbor:
                    </p>
                    <BlockMath math="\begin{gathered} \text{path 1: } g(s) + c(s, s') \\[6pt] \text{path 2: } g(\text{parent}(s)) + \lVert \text{parent}(s) - s' \rVert \;\;\text{if line-of-sight} \end{gathered}"/>
                    <Terms items={[
                        ["s,\\ s'", <>the node being expanded and the neighbor being relaxed</>],
                        ["g(\\cdot)", "cost of the cheapest path found so far from the start"],
                        ["c(s, s')", <>ordinary grid edge cost (1 or <InlineMath math="\sqrt 2"/>)</>],
                        ["\\text{parent}(s)", <><strong>the new term</strong>: the node <InlineMath math="s"/> was reached from, possibly many cells away</>],
                        ["\\lVert \\text{parent}(s) - s' \\rVert", "straight-line Euclidean distance of the shortcut leg"],
                    ]}/>
                    <p>
                        Path 2 skips <InlineMath math="s"/> and connects the neighbor straight to
                        the parent of <InlineMath math="s"/>. As these shortcuts chain together, a whole
                        zigzag stretch becomes a single straight segment that passes close to obstacle
                        corners.
                    </p>
                </>}
                ko={<>
                    <p>
                        Theta*는 탐색 <em>도중에</em> smoothing을 한다. <InlineMath math="s"/>를
                        확장할 때 이웃마다 부모 후보 두 개를 고려한다:
                    </p>
                    <BlockMath math="\begin{gathered} \text{path 1: } g(s) + c(s, s') \\[6pt] \text{path 2: } g(\text{parent}(s)) + \lVert \text{parent}(s) - s' \rVert \;\;\text{(line of sight가 있을 때)} \end{gathered}"/>
                    <Terms items={[
                        ["s,\\ s'", "확장 중인 노드와 relax 되는 이웃"],
                        ["g(\\cdot)", "시작점에서 지금까지 찾은 경로의 최소 비용"],
                        ["c(s, s')", <>일반적인 grid edge 비용 (1 또는 <InlineMath math="\sqrt 2"/>)</>],
                        ["\\text{parent}(s)", <><strong>새로 추가된 항</strong>: <InlineMath math="s"/>의 부모 노드. 여러 칸 떨어져 있을 수 있다</>],
                        ["\\lVert \\text{parent}(s) - s' \\rVert", "shortcut 구간의 유클리드 직선거리"],
                    ]}/>
                    <p>
                        path 2는 <InlineMath math="s"/>를 건너뛰고 이웃을 <InlineMath math="s"/>의
                        부모에 직선으로 잇는다. 이런 shortcut이 이어지면 지그재그 구간 전체가 장애물
                        모서리 가까이를 지나는 긴 직선 하나로 바뀐다.
                    </p>
                </>}
            />
            <T
                en={<>
                    <p>
                        <strong>The line-of-sight test.</strong> The test must agree with the motion
                        rule of the map. This repository uses a <em>supercover</em> traversal, based
                        on the grid traversal of Amanatides and Woo (1987), which visits every cell
                        that the segment between the two centres touches. If any visited cell is
                        blocked, there is no line of sight. When the segment passes exactly through
                        a grid corner, both cells beside the corner must be free, which is the same
                        condition as for a diagonal move. A segment with offsets{" "}
                        <InlineMath math="\Delta r"/> and <InlineMath math="\Delta c"/> crosses{" "}
                        <InlineMath math="|\Delta r| + |\Delta c|"/> grid lines, so one test costs{" "}
                        <InlineMath math="O(|\Delta r| + |\Delta c|)"/> cell reads. The robot is
                        treated as a point, and its radius must already be included in the map by
                        inflation.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>line-of-sight 검사.</strong> 검사 기준은 지도의 이동 규칙과 일치해야 한다. 이 저장소는
                        Amanatides and Woo(1987)의 grid 순회를 바탕으로 한 <em>supercover</em> 순회를 쓴다. 두 중심을
                        잇는 선분에 닿는 셀을 모두 방문하고, 그중 하나라도 막혀 있으면 line of sight가 없다고 판정한다. 선분이 grid 모서리를
                        정확히 지날 때는 그 모서리 양옆의 두 셀이 모두 free여야 한다. 대각 이동의 조건과 같다. 행과 열의 차이가{" "}
                        <InlineMath math="\Delta r"/>, <InlineMath math="\Delta c"/>인 선분은 격자선을{" "}
                        <InlineMath math="|\Delta r| + |\Delta c|"/>번 지나므로 검사 한 번에 셀을{" "}
                        <InlineMath math="O(|\Delta r| + |\Delta c|)"/>번 읽는다. 로봇은 점으로 취급하며, 로봇의 반지름은
                        inflation으로 지도에 미리 반영되어 있어야 한다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Any-angle</strong>: path vertices are grid cells, but the segments
                        between them can have any angle.</li>
                    <li><strong>Usually shorter than the optimal grid path</strong> (the sandbox below
                        shows the gap), but <strong>not guaranteed optimal</strong> among all
                        continuous paths. Daniel et al. (2010) give counterexamples. The measured
                        excess length is a fraction of a percent.</li>
                    <li><strong>Cost</strong>: one A*-like search, plus up to one line-of-sight
                        check per generated edge. On large maps these checks take more time than the
                        queue. Lazy Theta* reduces them.</li>
                    <li>The heuristic is Euclidean distance, which matches the straight-line{" "}
                        <InlineMath math="g"/> values.</li>
                </ul>}
                ko={<ul>
                    <li><strong>Any-angle</strong>: 경로의 꼭짓점은 grid 셀이지만, 그 사이 구간은
                        임의 각도의 직선이다.</li>
                    <li>대체로 <strong>grid 최적 경로보다 짧다</strong>(아래 sandbox에서 차이를 볼 수
                        있다). 다만 모든 연속 경로 중 <strong>최적이라는 보장은 없다</strong>. Daniel
                        et al.(2010)에 반례가 있다. 측정된 초과 길이는 1% 미만이다.</li>
                    <li><strong>비용</strong>: A*와 같은 탐색 한 번에, 생성되는 edge마다 최대 한
                        번의 line-of-sight 검사가 더해진다. 큰 맵에서는 큐 연산보다 이 검사에 시간이
                        더 든다. Lazy Theta*가 이 검사를 줄인다.</li>
                    <li>heuristic으로는 직선거리로 계산되는 <InlineMath math="g"/> 값에 맞춰
                        Euclidean 거리를 쓴다.</li>
                </ul>}
            />

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The structure is the same as A*, with OPEN/CLOSED, pop-min, and relaxation. The
                    difference is that relaxation has a second, straight-line option that uses the
                    parent of the expanded node. The start is its own parent:
                </p>}
                ko={<p>
                    OPEN/CLOSED, pop-min, relaxation으로 이루어진 구조는 A*와 같다. relaxation에
                    확장 노드의 부모를 이용하는 직선 선택지가 하나 추가될 뿐이다. 시작 노드의 부모는
                    자기 자신이다:
                </p>}
            />
            <Pseudocode code={`g[start] ← 0;  parent[start] ← start;  push start with key h(start)
while OPEN is not empty:
    s ← pop_min(OPEN);  move s to CLOSED
    if s = goal:  return follow parent links from goal            # 1
    p ← parent[s]
    for each neighbor s' of s not in CLOSED:
        if line_of_sight(p, s'):                                  # 2
            candidate ← g[p] + euclidean(p, s');   via ← p        # 3
        else:
            candidate ← g[s] + c(s, s');           via ← s        # 4
        if candidate < g[s']:
            g[s'] ← candidate;  parent[s'] ← via
            push s' with key g[s'] + h(s')`}/>
            <T
                en={<ol>
                    <li>Reconstruction follows parent links. Unlike in A*, consecutive nodes on the
                        path may be many cells apart, and each link is a straight segment.</li>
                    <li>There is one line-of-sight query per generated edge, and it starts from the{" "}
                        parent <InlineMath math="p"/>, not from{" "}
                        <InlineMath math="s"/>.</li>
                    <li>Path 2 connects straight to <InlineMath math="\text{parent}(s)"/>. When line of sight holds it is
                        never worse than path 1 (proof below), so it is taken without comparing.</li>
                    <li>Path 1 is the ordinary grid step. It is the fallback when a wall blocks the
                        line of sight, and it keeps the search complete.</li>
                </ol>}
                ko={<ol>
                    <li>경로는 부모 링크를 따라가며 복원한다. A*와 달리 이어진 두 노드가 여러 칸
                        떨어져 있을 수 있고, 각 링크가 직선 구간 하나다.</li>
                    <li>line-of-sight query는 생성되는 edge마다 한 번 한다. 출발점은{" "}
                        <InlineMath math="s"/>가 아니라 부모{" "}
                        <InlineMath math="p"/>다.</li>
                    <li>path 2는 <InlineMath math="\text{parent}(s)"/>에 직선으로 잇는다. line of sight가 있으면 path 1보다 나쁠 수
                        없으므로(아래 증명) 비교 없이 채택한다.</li>
                    <li>path 1은 일반적인 grid 스텝이다. 벽이 시야를 막을 때 쓰는 fallback이며, 덕분에
                        탐색의 completeness가 유지된다.</li>
                </ol>}
            />
            <Proof title={t("Lemma (path 2 is never worse than path 1)", "보조정리 (path 2는 path 1보다 나쁘지 않다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Setup.</strong> Every parent link is a straight segment, so
                            if <InlineMath math="\text{parent}(s) = p"/>, then{" "}
                            <InlineMath math="g(s) = g(p) + \lVert p - s \rVert"/>. With line of sight
                            from <InlineMath math="p"/> to <InlineMath math="s'"/>:
                        </p>
                        <BlockMath math="g(p) + \lVert p - s' \rVert \;\overset{\triangle}{\le}\; g(p) + \lVert p - s \rVert + \lVert s - s' \rVert \;=\; g(s) + \lVert s - s' \rVert \;\le\; g(s) + c(s, s')"/>
                        <Terms items={[
                            ["p", <><InlineMath math="\text{parent}(s)"/>, with line of sight to <InlineMath math="s'"/></>],
                            ["\\lVert \\cdot \\rVert", "Euclidean straight-line distance"],
                            ["\\overset{\\triangle}{\\le}", "triangle inequality: the straight segment p→s' is no longer than the detour p→s→s'"],
                            ["c(s, s')", <>grid edge cost, never below the straight distance <InlineMath math="\lVert s - s' \rVert"/></>],
                        ]}/>
                        <p>
                            So path 2 is never worse than path 1, and it can be taken without
                            comparing. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <strong>가정.</strong> 모든 부모 링크는 직선 구간이다. 따라서{" "}
                            <InlineMath math="\text{parent}(s) = p"/>이면{" "}
                            <InlineMath math="g(s) = g(p) + \lVert p - s \rVert"/>이다.{" "}
                            <InlineMath math="p"/>에서 <InlineMath math="s'"/>로 line of sight가 있으면
                            다음이 성립한다.
                        </p>
                        <BlockMath math="g(p) + \lVert p - s' \rVert \;\overset{\triangle}{\le}\; g(p) + \lVert p - s \rVert + \lVert s - s' \rVert \;=\; g(s) + \lVert s - s' \rVert \;\le\; g(s) + c(s, s')"/>
                        <Terms items={[
                            ["p", <><InlineMath math="\text{parent}(s)"/>. <InlineMath math="s'"/>로의 line of sight가 있다</>],
                            ["\\lVert \\cdot \\rVert", "유클리드 직선거리"],
                            ["\\overset{\\triangle}{\\le}", "삼각 부등식. 직선 p→s'는 우회 p→s→s'보다 길 수 없다"],
                            ["c(s, s')", <>grid edge 비용. 직선거리 <InlineMath math="\lVert s - s' \rVert"/>보다 작을 수 없다</>],
                        ]}/>
                        <p>
                            따라서 path 2는 path 1보다 나쁠 수 없고, 비교 없이 택해도 된다.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("A Case Where Theta* Is Not Optimal", "Theta*가 최적이 아닌 예")}</h2>
            <T
                en={<>
                    <p>
                        The lemma compares only two candidates, <InlineMath math="s"/> and{" "}
                        <InlineMath math="\text{parent}(s)"/>. The best parent of a cell may be
                        neither. The smallest maps already show this. Take 3 rows and 5 columns with
                        (1, 3) blocked, the start at (2, 4), and the goal at (0, 0).
                    </p>
                </>}
                ko={<>
                    <p>
                        보조정리는 후보 두 개, 즉 <InlineMath math="s"/>와{" "}
                        <InlineMath math="\text{parent}(s)"/>만 비교한다. 어떤 셀의 가장 좋은 부모는 둘 다 아닐 수 있다. 아주
                        작은 지도에서도 그런 예가 나온다. 3행 5열 지도에서 (1, 3)이 막혀 있고 시작은 (2, 4), 목표는 (0, 0)이라 하자.
                    </p>
                </>}
            />
            <ExampleGrid
                rows={[".....", "...#.", "....."]} start={[2, 4]} goal={[0, 0]}
                polylines={[
                    {points: [[4.5, 2.5], [2.5, 2.5], [0.5, 0.5]], tone: "path", label: t("Theta*, 4.828", "Theta*, 4.828")},
                    {points: [[4.5, 2.5], [3.5, 2.5], [0.5, 0.5]], tone: "accent", dashed: true, label: t("shortest any-angle path, 4.606", "가장 짧은 any-angle path, 4.606")},
                ]}
                caption={t("Theta* turns one cell too late on this map", "이 지도에서 Theta*는 한 칸 늦게 꺾는다")}/>
            <table>
                <thead>
                <tr><th><T en={<>expanded <InlineMath math="s"/></>} ko={<>확장한 <InlineMath math="s"/></>}/></th><th><InlineMath math="f(s)"/></th><th>{t("what happens at the neighbours", "이웃에서 일어나는 일")}</th></tr>
                </thead>
                <tbody>
                <tr><td>(2,4)</td><td>4.472</td><td><T en={<>(2,3) and (1,4) get <InlineMath math="g = 1"/> with parent (2,4)</>} ko={<>(2,3)과 (1,4)의 <InlineMath math="g = 1"/>, 부모는 (2,4)</>}/></td></tr>
                <tr><td>(2,3)</td><td>4.606</td><td><T en={<>(2,2) is visible from (2,4), so path 2 gives it parent (2,4) and <InlineMath math="g = 2"/></>} ko={<>(2,2)는 (2,4)에서 보이므로 path 2에 의해 부모가 (2,4), <InlineMath math="g = 2"/>가 된다</>}/></td></tr>
                <tr><td>(2,2)</td><td>4.828</td><td><T en={<>(1,1) is not visible from (2,4), so path 1 gives it parent (2,2) and <InlineMath math="g = 2 + \sqrt{2} = 3.414"/></>} ko={<>(1,1)은 (2,4)에서 보이지 않으므로 path 1에 의해 부모가 (2,2), <InlineMath math="g = 2 + \sqrt{2} = 3.414"/>가 된다</>}/></td></tr>
                <tr><td>(1,1)</td><td>4.828</td><td><T en={<>the goal is visible from (2,2), so path 2 gives <InlineMath math="g = 2 + 2\sqrt{2} = 4.828"/></>} ko={<>목표가 (2,2)에서 보이므로 path 2에 의해 <InlineMath math="g = 2 + 2\sqrt{2} = 4.828"/>이 된다</>}/></td></tr>
                <tr><td>(0,0)</td><td>4.828</td><td>{t("goal, stop", "목표, 종료")}</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The shortest any-angle path turns at (2, 3) and has length{" "}
                        <InlineMath math="1 + \sqrt{13} = 4.606"/>. In the third row the cell (1, 1)
                        would get <InlineMath math="g = 1 + \sqrt{5} = 3.236"/> from (2, 3), which
                        sees it. But (2, 3) is neither the expanded cell (2, 2) nor its parent (2,
                        4). When path 2 was chosen for (2, 2), it was the right choice for (2, 2)
                        itself, and it removed (2, 3) from every later comparison. The result,
                        4.828, is here no better than the A* path{" "}
                        <InlineMath math="2 + 2\sqrt{2}"/>.
                    </p>
                    <p>
                        The same mechanism breaks the proof of A*. That proof needs{" "}
                        <InlineMath math="g(s)"/> to be final when <InlineMath math="s"/> is
                        expanded, and here the cost of (1, 1) is still too high at that moment.
                        Theta* also lacks monotone <InlineMath math="f"/> values, since a new cell
                        can be connected to a parent far behind the expanded one and receive a
                        smaller <InlineMath math="f"/> than the cell that generated it.
                    </p>
                    <p>
                        <strong>How large the loss is.</strong> In the experiments of Daniel et al.
                        (2010) on <InlineMath math="100 \times 100"/> grids with random obstacles,
                        the average path length of Theta* was 114.93 against 114.69 for the true
                        shortest path with 20% blocked cells, and 115.22 against 114.96 with 30%.
                        The excess is about 0.2%. The grid-optimal path averaged about 120.3,
                        roughly 5% longer. Where the shortest path itself is required, the
                        visibility graph and Anya pages describe two alternatives.
                    </p>
                </>}
                ko={<>
                    <p>
                        가장 짧은 any-angle path는 (2, 3)에서 꺾으며 길이는{" "}
                        <InlineMath math="1 + \sqrt{13} = 4.606"/>이다. 셋째 행에서 (2, 3)은 (1, 1)을 볼 수 있고,
                        (2, 3)을 부모로 하면 (1, 1)은 <InlineMath math="g = 1 + \sqrt{5} = 3.236"/>을 얻는다.
                        그런데 (2, 3)은 확장한 셀 (2, 2)도 아니고 그 부모 (2, 4)도 아니다. (2, 2)에 path 2를 택한 것은 (2,
                        2)만 보면 옳은 선택이었지만, 그 선택으로 (2, 3)은 이후의 모든 비교에서 빠졌다. 이 예에서 Theta*의 결과 4.828은 A*
                        경로 <InlineMath math="2 + 2\sqrt{2}"/>보다 나을 것이 없다.
                    </p>
                    <p>
                        A*의 최적성 증명이 여기에 적용되지 않는 이유도 같다. 그 증명에는 <InlineMath math="s"/>를 확장할 때{" "}
                        <InlineMath math="g(s)"/>가 확정되어 있어야 하는데, 이 예에서는 (1, 1)을 확장하는 순간에도 비용이 실제보다
                        크다. Theta*에서는 <InlineMath math="f"/> 값도 단조롭지 않다. 새 셀이 확장한 셀보다 훨씬 뒤에 있는 부모에
                        연결되면서, 자신을 생성한 셀보다 작은 <InlineMath math="f"/>를 받을 수 있기 때문이다.
                    </p>
                    <p>
                        <strong>손실의 크기.</strong> Daniel et al.(2010)이 무작위 장애물이 있는{" "}
                        <InlineMath math="100 \times 100"/> grid에서 측정한 평균 경로 길이는, 20%가 막힌 경우 Theta*가
                        114.93이고 실제 최단 경로가 114.69다. 30%가 막힌 경우는 115.22와 114.96이다. 초과분은 약 0.2%다. grid
                        최적 경로의 평균은 약 120.3으로 5%쯤 더 길다. 최단 경로 자체가 필요할 때 쓸 수 있는 두 가지 방법은 visibility
                        graph와 Anya 페이지에서 다룬다.
                    </p>
                </>}
            />

            <h2>{t("Measured Cost", "측정한 비용")}</h2>
            <T
                en={<>
                    <p>
                        The table was produced with the repository's Python planners in their
                        default configuration. A* and Theta* expand similar numbers of nodes. The
                        additional work of Theta* is the last column.
                    </p>
                </>}
                ko={<>
                    <p>
                        저장소의 Python planner를 기본 설정으로 실행한 결과다. A*와 Theta*가 확장하는 노드 수는 비슷하고, Theta*가
                        추가로 하는 일은 마지막 열에 있다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("map", "맵")}</th><th>{t("A* cost", "A* 비용")}</th><th>{t("Theta* cost", "Theta* 비용")}</th><th>{t("A* expansions", "A* 확장")}</th><th>{t("Theta* expansions", "Theta* 확장")}</th><th>{t("line-of-sight tests", "line-of-sight 검사")}</th></tr>
                </thead>
                <tbody>
                <tr><td>open01</td><td>25.213</td><td>24.241</td><td>71</td><td>66</td><td>291</td></tr>
                <tr><td>maze01</td><td>28.728</td><td>27.748</td><td>108</td><td>104</td><td>367</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The Theta* path has 2 segments on open01 and 3 on maze01, and the A* path
                        has 4 on both. The main difference is direction: every segment of the A*
                        path follows a multiple of 45°, and the Theta* segments point where the
                        geometry requires. Each generated edge costs one line-of-sight test, and
                        each test reads up to several dozen cells on larger maps.
                    </p>
                </>}
                ko={<>
                    <p>
                        Theta* 경로의 구간은 open01에서 2개, maze01에서 3개고 A* 경로는 두 맵에서 모두 4개다. 더 큰 차이는 방향이다.
                        A* 경로의 구간은 모두 45°의 배수 방향이고, Theta*의 구간은 기하가 요구하는 방향을 그대로 따른다. 생성되는 edge마다
                        line-of-sight 검사가 한 번 들고, 맵이 커지면 검사 한 번에 셀을 수십 개까지 읽는다.
                    </p>
                </>}
            />

            <h2>{t("When the Assumptions Do Not Hold", "가정이 성립하지 않는 경우")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Non-uniform costs.</strong> The lemma equates cost with length. On a
                        costmap in which cells near obstacles are more expensive, the straight
                        segment of path 2 may cross expensive cells that path 1 avoids. The cost of
                        a segment is then the sum of the cell costs weighted by the length inside
                        each cell, which the supercover traversal can compute along the way. Path 2
                        is no longer always at least as good, so both costs have to be computed and
                        compared. With pure length as cost, as implemented here, the path tends to
                        run close to obstacle corners, and the clearance has to come from inflation.
                    </p>
                    <p>
                        <strong>Different rules for steps and for visibility.</strong> The search is
                        complete because every grid step passes the line-of-sight test. If the map
                        allows corner-cutting but the test forbids it, or the reverse, a parent link
                        can be valid under one rule and in collision under the other. The two rules
                        must be changed together.
                    </p>
                    <p>
                        <strong>Weighted heuristic.</strong> The implementation accepts a heuristic
                        weight <InlineMath math="w"/>. Since even <InlineMath math="w = 1"/> gives
                        no optimality guarantee, <InlineMath math="w > 1"/> gives up nothing that
                        was guaranteed, but the factor <InlineMath math="w"/> that holds for
                        weighted A* does not transfer to Theta*, because its proof needs final costs
                        along the optimal path.
                    </p>
                    <p>
                        <strong>Heading at the turns.</strong> The segments are straight and meet at
                        an angle. The path has fewer turns than a grid path, but a vehicle with a
                        minimum turn radius still cannot follow a corner exactly. Such vehicles need
                        Hybrid A* or a smoothing step.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>비용이 균일하지 않은 경우.</strong> 보조정리는 비용과 길이를 같은 것으로 본다. 장애물 근처의 셀이 더 비싼
                        costmap에서는 path 2의 직선이 path 1이 피해 가는 비싼 셀을 지날 수 있다. 이때 구간의 비용은 각 셀의 비용에 그 셀
                        안을 지나는 길이를 곱해 더한 값이고, supercover 순회를 하면서 함께 계산할 수 있다. path 2가 항상 path 1 이하라는
                        보장이 없으므로 두 비용을 모두 계산해 비교해야 한다. 여기 구현처럼 길이만 비용으로 쓰면 경로가 장애물 모서리에 가깝게 지나가기 쉽고,
                        여유 거리는 inflation으로 확보해야 한다.
                    </p>
                    <p>
                        <strong>스텝과 시야의 규칙이 다른 경우.</strong> 탐색이 완전한 것은 모든 grid 스텝이 line-of-sight 검사를
                        통과하기 때문이다. 지도는 corner-cutting을 허용하는데 검사는 금지하거나 그 반대이면, 한 규칙에서 유효한 부모 링크가 다른
                        규칙에서는 충돌이 된다. 두 규칙은 함께 바꿔야 한다.
                    </p>
                    <p>
                        <strong>heuristic weight.</strong> 구현은 heuristic weight <InlineMath math="w"/>를
                        받는다. <InlineMath math="w = 1"/>에서도 최적성이 보장되지 않으므로{" "}
                        <InlineMath math="w > 1"/>로 바꾼다고 잃는 보장은 없다. 다만 weighted A*의 한계{" "}
                        <InlineMath math="w"/>배는 Theta*에 적용되지 않는다. 그 증명에는 최적 경로 위의 비용이 확정되어 있어야 하기
                        때문이다.
                    </p>
                    <p>
                        <strong>꺾이는 지점의 heading.</strong> 각 구간은 직선이고 서로 각을 이루며 만난다. grid 경로보다 회전은
                        적지만, 최소 회전 반경이 있는 차량은 여전히 모서리를 그대로 따라갈 수 없다. 이런 차량에는 Hybrid A*나 smoothing
                        단계가 필요하다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    The first figure shows the line-of-sight test that both this site's engines and the
                    repository use. It is a supercover walk that visits every cell the segment crosses.
                    The second is the planner. In the pillar sandbox, turn on the A* overlay and compare
                    the dashed A* path, limited to 45° moves, with the straight segments of Theta*. Both
                    costs are shown.
                </p>}
                ko={<p>
                    첫 번째 figure는 이 사이트의 엔진과 저장소가 함께 쓰는 line-of-sight 검사다. 선분이
                    지나는 모든 셀을 방문하는 supercover 순회를 쓴다. 두 번째는 planner다. 기둥
                    sandbox에서 A* overlay를 켜고, 45° 이동만 하는 점선 경로와 Theta*의 직선 구간을
                    비교할 수 있다. 두 경로의 비용도 함께 표시된다.
                </p>}
            />
            <SupercoverLos/>
            <ThetaStarSandbox/>
            <TraceReplay algo="theta_star" maps={["open01", "maze01"]} label={t(
                "Traces recorded from the repository's Theta* demo. Parent links skip over many cells where shortcuts form",
                "저장소의 Theta* demo를 실행해 기록한 trace. shortcut이 생긴 곳에서는 부모 링크가 여러 칸을 건너뛴다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation does not use the shared best-first core, because any-angle
                    search needs the Euclidean heuristic and the two-path relaxation.
                </p>}
                ko={<p>
                    구현은 공유 best-first 코어를 쓰지 않는다. any-angle 탐색에는 Euclidean
                    heuristic과 두 갈래 relaxation이 필요하기 때문이다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/search/theta_star.py",
                            code: thetaPy,
                            href: `${REPO}/python/navigation/global_planning/search/theta_star.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/search/theta_star.cpp",
                            code: thetaCpp,
                            href: `${REPO}/cpp/src/global_planning/search/theta_star.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete Theta* implementation",
                    "Theta* 전체 구현",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    A. Nash, K. Daniel, S. Koenig, A. Felner,{" "}
                    <a href="https://cdn.aaai.org/AAAI/2007/AAAI07-187.pdf" target="_blank"
                       rel="noopener noreferrer">
                        <em>Theta*: Any-Angle Path Planning on Grids</em>
                    </a>,
                    AAAI Conference on Artificial Intelligence, 2007.
                </li>
                <li>
                    K. Daniel, A. Nash, S. Koenig, A. Felner,{" "}
                    <a href="https://doi.org/10.1613/jair.2994" target="_blank"
                       rel="noopener noreferrer">
                        <em>Theta*: Any-Angle Path Planning on Grids</em>
                    </a>,
                    Journal of Artificial Intelligence Research, 2010.
                </li>
                <li>
                    J. Amanatides, A. Woo,{" "}
                    <a href="http://www.cse.yorku.ca/~amana/research/grid.pdf" target="_blank"
                       rel="noopener noreferrer">
                        <em>A Fast Voxel Traversal Algorithm for Ray Tracing</em>
                    </a>,
                    Eurographics, 1987.
                </li>
            </ol>
        </>
    )
}

export default ThetaStar
