import {ReactNode} from "react";
import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import ThetaStarSandbox from "../../../../components/panels/global/theta_star/ThetaStarSandbox";
import SupercoverLos from "../../../../components/panels/global/theta_star/SupercoverLos";
import thetaPy from "../../../../../../python/navigation/global_planning/search/theta_star.py?raw";
import thetaCpp from "../../../../../../cpp/src/global_planning/search/theta_star.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

// 접이식 논증 블록 — 본문 흐름은 직관 중심으로 유지하고, 형식 논증은 원할 때만 편다.
const Proof = ({title, children}: {title: string; children: ReactNode}) => (
    <details className="border border-border rounded-xl px-4 py-3 my-4 bg-surface">
        <summary className="font-semibold cursor-pointer select-none">{title}</summary>
        <div className="pt-3">{children}</div>
    </details>
)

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
                        An 8-connected grid path can only move in multiples of 45°. Its length exceeds
                        the true shortest path by up to <InlineMath math="\approx 8\%"/>{" "}
                        (<InlineMath math="2\cos(\pi/8)/(1+\cos(\pi/4)) - 1"/> in the worst
                        direction), even without obstacles. The path also <em>looks</em> wrong, with
                        long zigzags where a straight line would fit. Smoothing the A* path afterwards
                        helps, but does not fully solve the problem. The smoother only sees the one path
                        A* returned, and that path may go around the wrong side of an obstacle.
                    </p>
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
                        8-connected grid 경로는 45°의 배수로만 움직인다. 그래서 장애물이 없어도 실제
                        최단 경로보다 최대 <InlineMath math="\approx 8\%"/>{" "}
                        (최악 방향에서 <InlineMath math="2\cos(\pi/8)/(1+\cos(\pi/4)) - 1"/>) 길어진다.{" "}
                        <em>모양도</em> 어색하다. 직선으로 갈 수 있는 자리에 긴 지그재그가 생긴다. A*
                        경로를 나중에 smoothing 하면 나아지지만 완전히 해결되지는 않는다. smoother는
                        A*가 반환한 경로 하나만 보는데, 그 경로가 장애물의 엉뚱한 쪽으로 돌아간 것일
                        수도 있다.
                    </p>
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
