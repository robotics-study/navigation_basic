import {T, useTr} from "../../../../libs/i18n";
import Terms from "../../../../components/math/Terms";
import {BlockMath, InlineMath} from "../../../../components/math/Tex";
import Proof from "../../../../components/Proof";
import ExampleGrid from "../../../../components/panels/global/ExampleGrid";
import Pseudocode from "../../../../components/Pseudocode";
import CodeTabs from "../../../../components/CodeTabs";
import TraceReplay from "../../../../components/panels/global/TraceReplay";
import JpsSandbox from "../../../../components/panels/global/jps/JpsSandbox";
import jpsPy from "../../../../../../python/navigation/global_planning/search/jps.py?raw";
import jpsCpp from "../../../../../../cpp/src/global_planning/search/jps.cpp?raw";

const REPO = "https://github.com/robotics-study/navigation/blob/main"

const Jps = () => {
    const t = useTr()
    return (
        <>
            <T
                en={<p>
                    On an open grid, much of what A* expands is redundant. Reordering the same moves
                    gives another path of identical cost, so the number of optimal staircase paths
                    between two points can grow exponentially with distance. A* expands nodes on many
                    of these equivalent paths. Jump Point Search (Harabor &amp; Grastien, 2011) removes
                    this symmetry using only the geometry of the grid. It needs no preprocessing and no
                    extra memory, finds paths of the same optimal cost, and often expands an order of
                    magnitude fewer nodes.
                </p>}
                ko={<p>
                    장애물이 드문 grid에서는 A* 확장의 상당 부분이 중복이다. 같은 이동의 순서만 바꿔도
                    비용이 똑같은 경로가 되므로, 두 점 사이의 최적 계단 경로는 거리에 따라 지수적으로
                    많아질 수 있다. A*는 이런 동치 경로 위의 노드를 여럿 확장한다. Jump Point
                    Search(Harabor &amp; Grastien, 2011)는 grid의 기하만 이용해 이 대칭을 없앤다.
                    전처리도 추가 메모리도 필요 없다. 최적 비용은 A*와 같고, 확장 수는 10분의 1
                    수준으로 줄어드는 경우가 많다.
                </p>}
            />

            <h2>{t("Path Symmetry", "Path symmetry")}</h2>
            <T
                en={<>
                    <p>
                        The problem is the one A* solves, restricted to one kind of map. The map is
                        a grid in which every free cell costs the same to cross, moves go to the
                        eight neighbours, a straight move costs <InlineMath math="1"/>, and a
                        diagonal move costs <InlineMath math="\sqrt{2}"/>. Given a start and a goal
                        cell, a cheapest path is sought.
                    </p>
                    <p>
                        On such a grid the cost of a path in open space depends only on how many
                        straight and diagonal moves it contains, not on their order. Let the goal be{" "}
                        <InlineMath math="m"/> rows and <InlineMath math="n"/> columns away with{" "}
                        <InlineMath math="m \le n"/>. A cheapest path uses <InlineMath math="m"/>{" "}
                        diagonal and <InlineMath math="n - m"/> straight moves, and any order gives
                        the same cost, so the number of cheapest paths is
                    </p>
                </>}
                ko={<>
                    <p>
                        A*가 푸는 문제와 같지만 지도의 종류를 한정한다. free 셀을 지나는 비용이 모두 같은 grid에서 여덟 이웃으로 움직이며, 직선
                        이동의 비용은 <InlineMath math="1"/>, 대각 이동의 비용은 <InlineMath math="\sqrt{2}"/>다.
                        시작 셀과 목표 셀이 주어질 때 비용이 가장 작은 경로를 구한다.
                    </p>
                    <p>
                        장애물이 없는 곳에서 경로의 비용은 직선 이동과 대각 이동의 횟수로만 정해지고 순서와는 관계가 없다. 목표가{" "}
                        <InlineMath math="m"/>행, <InlineMath math="n"/>열 떨어져 있고{" "}
                        <InlineMath math="m \le n"/>이라 하자. 최소 비용 경로는 대각 이동 <InlineMath math="m"/>번과
                        직선 이동 <InlineMath math="n - m"/>번으로 이루어지고, 어떤 순서로 섞어도 비용이 같다. 따라서 최소 비용 경로의
                        수는 다음과 같다.
                    </p>
                </>}
            />
            <BlockMath math="\binom{n}{m} \;=\; \frac{n!}{m!\,(n-m)!}, \qquad m = 8,\; n = 20 \;\Rightarrow\; \binom{20}{8} = 125\,970"/>
            <Terms items={[
                ["m", t("row offset between start and goal, which equals the number of diagonal moves", "시작과 목표의 행 차이. 대각 이동의 횟수와 같다")],
                ["n", t("column offset, which equals the total number of moves", "열 차이. 전체 이동 횟수와 같다")],
            ]}/>
            <T
                en={<>
                    <p>
                        All cells on these paths have the same <InlineMath math="f"/> under the
                        octile heuristic, and A* may expand every one of them. Two paths that differ
                        only in the order of their moves are called <em>symmetric</em>. JPS keeps
                        one representative of each group, the <em>diagonal-first</em> path, in which
                        no straight move followed by a diagonal move could be exchanged for a
                        diagonal move followed by a straight one.
                    </p>
                </>}
                ko={<>
                    <p>
                        octile heuristic을 쓰면 이 경로들 위의 셀은 <InlineMath math="f"/>가 모두 같아서 A*가 전부 확장할 수
                        있다. 이동의 순서만 다른 두 경로를 <em>symmetric</em>하다고 한다. JPS는 이런 경로 무리에서 대표 하나만 남긴다.
                        남기는 것은 <em>diagonal-first</em> path로, 직선 이동 다음의 대각 이동을 대각 이동 다음의 직선 이동으로 바꿀
                        수 있는 곳이 더는 없는 경로다.
                    </p>
                </>}
            />

            <h2>{t("Pruning Rules and Jump Points", "Pruning 규칙과 jump point")}</h2>
            <T
                en={<>
                    <p>
                        Let the search be at cell <InlineMath math="x"/>, reached from the
                        neighbouring cell <InlineMath math="p"/>. A neighbour <InlineMath math="n"/>{" "}
                        of <InlineMath math="x"/> need not be generated from <InlineMath math="x"/>{" "}
                        if <InlineMath math="n"/> can be reached from <InlineMath math="p"/> without{" "}
                        <InlineMath math="x"/> at no greater cost. Harabor and Grastien compare the
                        two costs inside the <InlineMath math="3 \times 3"/> block around{" "}
                        <InlineMath math="x"/>:
                    </p>
                </>}
                ko={<>
                    <p>
                        탐색이 이웃 셀 <InlineMath math="p"/>에서 와서 셀 <InlineMath math="x"/>에 있다고 하자.{" "}
                        <InlineMath math="x"/>의 이웃 <InlineMath math="n"/>을 <InlineMath math="x"/>{" "}
                        없이도 <InlineMath math="p"/>에서 같거나 작은 비용으로 갈 수 있다면 <InlineMath math="x"/>에서{" "}
                        <InlineMath math="n"/>을 생성할 필요가 없다. Harabor and Grastien은{" "}
                        <InlineMath math="x"/>를 둘러싼 <InlineMath math="3 \times 3"/> 블록 안에서 두 비용을
                        비교한다.
                    </p>
                </>}
            />
            <BlockMath math="\begin{aligned} p \to x \text{ straight:} \quad & \mathrm{len}(\langle p, \dots, n \rangle \setminus x) \;\le\; \mathrm{len}(\langle p, x, n \rangle) \\ p \to x \text{ diagonal:} \quad & \mathrm{len}(\langle p, \dots, n \rangle \setminus x) \;<\; \mathrm{len}(\langle p, x, n \rangle) \end{aligned}"/>
            <Terms items={[
                ["p,\\ x,\\ n", t("parent cell, current cell, and the neighbour under test", "부모 셀, 현재 셀, 검사하는 이웃")],
                ["\\langle p, x, n \\rangle", <T en={<>the two-move path from <InlineMath math="p"/> to <InlineMath math="n"/> through <InlineMath math="x"/></>} ko={<><InlineMath math="p"/>에서 <InlineMath math="x"/>를 거쳐 <InlineMath math="n"/>으로 가는 두 스텝 경로</>}/>],
                ["\\langle p, \\dots, n \\rangle \\setminus x", <T en={<>a shortest path from <InlineMath math="p"/> to <InlineMath math="n"/> inside the block that does not visit <InlineMath math="x"/></>} ko={<>블록 안에서 <InlineMath math="x"/>를 지나지 않고 <InlineMath math="p"/>에서 <InlineMath math="n"/>으로 가는 최단 경로</>}/>],
                ["\\mathrm{len}", t("path cost. A neighbour that satisfies the inequality is pruned", "경로 비용. 부등식을 만족하는 이웃은 pruning한다")],
            ]}/>
            <T
                en={<>
                    <p>
                        The straight rule uses <InlineMath math="\le"/> and the diagonal rule uses{" "}
                        <InlineMath math="<"/>. That difference encodes diagonal-first: when the alternative costs the same, the path that turned diagonally before <InlineMath math="x"/> is kept. The neighbours that survive when the block has no obstacle are the <em>natural neighbours</em>. A neighbour that is not natural but survives because an obstacle blocks the alternative path is a <em>forced neighbour</em>.
                    </p>
                    <p>
                        <strong>The rules on this repository's grid.</strong> The 2011 paper allows
                        a diagonal move that touches an obstacle corner. This repository forbids
                        corner-cutting: a diagonal move is legal only if both cells beside it are
                        free. Harabor and Grastien (2014) use the same convention and note that
                        forced neighbours then no longer need to be tested on diagonal moves. The
                        surviving neighbours follow from the inequalities. Take a move east, with N,
                        E, S, W for the compass directions, so <InlineMath math="p"/> is W of{" "}
                        <InlineMath math="x"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        직선 규칙은 <InlineMath math="\le"/>, 대각 규칙은{" "}
                        <InlineMath math="<"/>를 쓴다. 이 차이가 diagonal-first를 나타낸다. 비용이 같은 대안이 있으면 <InlineMath math="x"/>보다 먼저 대각으로 꺾은 경로를 남긴다는 뜻이다. 블록에 장애물이 없을 때 남는 이웃이 <em>natural neighbour</em>다. natural neighbour는 아니지만 장애물이 대안 경로를 막아서 남는 이웃이 <em>forced neighbour</em>다.
                    </p>
                    <p>
                        <strong>이 저장소의 grid에서 쓰는 규칙.</strong> 2011년 논문은 장애물 모서리에 닿는 대각 이동을 허용한다. 이
                        저장소는 corner-cutting을 금지하며, 대각 이동은 양옆의 두 셀이 모두 free일 때만 가능하다. Harabor and
                        Grastien(2014)도 같은 규약을 쓰고, 이때는 대각 이동에서 forced neighbour를 검사하지 않아도 된다고 적었다.
                        남는 이웃은 위 부등식에서 바로 나온다. 동쪽으로 이동했다고 하고 방위를 N, E, S, W로 적으면{" "}
                        <InlineMath math="p"/>는 <InlineMath math="x"/>의 W다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("neighbour of x", "x의 이웃")}</th><th>{t("through x", "x를 거칠 때")}</th><th>{t("without x", "x 없이")}</th><th>{t("result", "결과")}</th></tr>
                </thead>
                <tbody>
                <tr><td>N</td><td><InlineMath math="1 + 1 = 2"/></td><td><T en={<>NW free: diagonal <InlineMath math="p \to"/> N, <InlineMath math="\sqrt{2}"/></>} ko={<>NW가 free: 대각 <InlineMath math="p \to"/> N, <InlineMath math="\sqrt{2}"/></>}/></td><td>{t("pruned", "pruning")}</td></tr>
                <tr><td>NE</td><td><InlineMath math="1 + \sqrt{2}"/></td><td><T en={<>NW free: <InlineMath math="p \to"/> N <InlineMath math="\to"/> NE, <InlineMath math="\sqrt{2} + 1"/> (equal)</>} ko={<>NW가 free: <InlineMath math="p \to"/> N <InlineMath math="\to"/> NE, <InlineMath math="\sqrt{2} + 1"/> (같음)</>}/></td><td>{t("pruned", "pruning")}</td></tr>
                <tr><td>N, NE</td><td><T en={<><InlineMath math="2"/> and <InlineMath math="1 + \sqrt{2}"/></>} ko={<><InlineMath math="2"/>와 <InlineMath math="1 + \sqrt{2}"/></>}/></td><td>{t("NW blocked, N free: no path as short", "NW가 막히고 N이 free: 이만큼 짧은 경로가 없음")}</td><td>{t("both forced", "둘 다 forced")}</td></tr>
                <tr><td>E</td><td><InlineMath math="2"/></td><td><T en={<>at least <InlineMath math="2\sqrt{2}"/></>} ko={<><InlineMath math="2\sqrt{2}"/> 이상</>}/></td><td>{t("natural", "natural")}</td></tr>
                </tbody>
            </table>
            <T
                en={<>
                    <p>
                        The south side is the mirror image. NW is the cell diagonally{" "}
                        <em>behind</em> the direction of travel, which is why the implementation
                        tests for a blocked cell behind and a free cell beside. If N itself is
                        blocked, NE cannot be reached from <InlineMath math="x"/> at all, because
                        the diagonal would cut the corner of N. It is reached one cell later, where
                        the same test then succeeds.
                    </p>
                    <p>
                        After a diagonal move north-east, <InlineMath math="p"/> is SW of{" "}
                        <InlineMath math="x"/>, and the legality of the move guarantees that S and W
                        are free. The neighbours N, E, and NE are natural. NW costs{" "}
                        <InlineMath math="2\sqrt{2}"/> through <InlineMath math="x"/> but only{" "}
                        <InlineMath math="2"/> through W if that route is open. If NW can be entered
                        from <InlineMath math="x"/> at all, both N and W must be free, so the route{" "}
                        <InlineMath math="p \to"/> W <InlineMath math="\to"/> NW is open and NW is
                        pruned. SE is pruned by symmetry. No neighbour is forced.
                    </p>
                    <p>
                        <strong>Jump points.</strong> Applied repeatedly, the rules make most cells
                        pass-through cells with a single natural successor. JPS moves over them
                        without touching the queue. The cell <InlineMath math="y"/> is the <em>jump
                        point</em> from <InlineMath math="x"/> in direction{" "}
                        <InlineMath math="\vec{d}"/> if <InlineMath math="y = x + k\vec{d}"/> for
                        the smallest <InlineMath math="k \ge 1"/> such that one of the following
                        holds:
                    </p>
                    <ol>
                        <li>
                            <InlineMath math="y"/> is the goal.
                        </li>
                        <li>
                            <InlineMath math="y"/> has a forced neighbour.
                        </li>
                        <li>
                            <InlineMath math="\vec{d}"/> is diagonal, and a horizontal or vertical
                            move from <InlineMath math="y"/> along one of the two components of{" "}
                            <InlineMath math="\vec{d}"/> leads to a jump point by condition 1 or 2.
                        </li>
                    </ol>
                    <p>
                        The third condition stops a diagonal run where the path may have to turn
                        onto a straight segment. If a wall is met before any condition holds, there
                        is no jump point in that direction. The successors of <InlineMath math="x"/>{" "}
                        are the jump points in its natural and forced directions, and the edge to{" "}
                        <InlineMath math="y"/> costs <InlineMath math="k"/> for a straight and{" "}
                        <InlineMath math="k\sqrt{2}"/> for a diagonal direction.
                    </p>
                </>}
                ko={<>
                    <p>
                        남쪽은 대칭이다. NW는 진행 방향에서 볼 때 대각선 <em>뒤쪽</em> 셀이다. 구현이 뒤쪽 셀이 막히고 옆 셀이 free인지를
                        검사하는 이유가 여기에 있다. N 자체가 막혀 있으면 <InlineMath math="x"/>에서 NE로 갈 수 없다. 대각 이동이 N의
                        모서리를 지나기 때문이다. 이 경우 NE는 한 칸 더 나아간 곳에서 도달하고, 같은 검사가 그곳에서 성립한다.
                    </p>
                    <p>
                        북동쪽 대각 이동 뒤에는 <InlineMath math="p"/>가 <InlineMath math="x"/>의 SW이고, 그 이동이
                        가능했으므로 S와 W는 free다. natural neighbour는 N, E, NE다. NW는{" "}
                        <InlineMath math="x"/>를 거치면 <InlineMath math="2\sqrt{2}"/>지만 W를 거치는 길이 열려
                        있으면 <InlineMath math="2"/>다. <InlineMath math="x"/>에서 NW로 갈 수 있다면 N과 W가 모두
                        free이므로 <InlineMath math="p \to"/> W <InlineMath math="\to"/> NW도 열려 있고, NW는
                        pruning된다. SE도 대칭으로 pruning된다. forced neighbour는 생기지 않는다.
                    </p>
                    <p>
                        <strong>Jump point.</strong> 규칙을 반복해서 적용하면 대부분의 셀은 natural successor가 하나뿐이라
                        그냥 지나가는 셀이 된다. JPS는 이런 셀을 큐에 넣지 않고 지나간다.{" "}
                        <InlineMath math="y = x + k\vec{d}"/>이고 다음 조건 중 하나가 처음 성립하는{" "}
                        <InlineMath math="k \ge 1"/>일 때, <InlineMath math="y"/>를{" "}
                        <InlineMath math="x"/>에서 방향 <InlineMath math="\vec{d}"/>로의 <em>jump
                        point</em>라 한다.
                    </p>
                    <ol>
                        <li>
                            <InlineMath math="y"/>가 목표다.
                        </li>
                        <li>
                            <InlineMath math="y"/>에 forced neighbour가 있다.
                        </li>
                        <li>
                            <InlineMath math="\vec{d}"/>가 대각이고, <InlineMath math="\vec{d}"/>의 두 성분 중
                            하나를 따라 <InlineMath math="y"/>에서 수평 또는 수직으로 가면 조건 1이나 2를 만족하는 jump point가
                            나온다.
                        </li>
                    </ol>
                    <p>
                        세 번째 조건은 경로가 직선 구간으로 꺾어야 할 수도 있는 곳에서 대각 진행을 멈추게 한다. 어떤 조건도 성립하기 전에 벽을 만나면 그
                        방향에는 jump point가 없다. <InlineMath math="x"/>의 successor는 natural 방향과 forced
                        방향의 jump point이고, <InlineMath math="y"/>로 가는 edge의 비용은 직선이면{" "}
                        <InlineMath math="k"/>, 대각이면 <InlineMath math="k\sqrt{2}"/>다.
                    </p>
                </>}
            />

            <h2>{t("Properties and Complexity", "성질과 복잡도")}</h2>
            <T
                en={<ul>
                    <li><strong>Same optimal cost as A*</strong>. Pruning removes only symmetric
                        duplicates, and at least one cheapest route always remains. The proof is given
                        below. On 1,500 random grids the repository's JPS and Dijkstra returned the same
                        cost every time.</li>
                    <li><strong>No preprocessing, no extra memory</strong>. Everything is derived
                        from single-cell occupancy checks at query time, so it works on maps that
                        change between queries.</li>
                    <li><strong>Far fewer expansions</strong>. The scans still visit cells, but
                        checking a cell is much cheaper than a queue insertion. In dense clutter the
                        advantage shrinks and expansions approach those of plain A*.</li>
                    <li><strong>Uniform-cost 8-connected grids only</strong>. The symmetry argument
                        does not hold with weighted cells or on arbitrary graphs.</li>
                </ul>}
                ko={<ul>
                    <li><strong>최적 비용이 A*와 같다.</strong> pruning은 대칭인 중복 경로만
                        제거하므로 최적 경로가 적어도 하나는 남는다. 증명은 아래에 있다. 무작위 grid
                        1,500개에서 저장소의 JPS와 Dijkstra가 반환한 비용은 모두 같았다.</li>
                    <li><strong>전처리도 추가 메모리도 없다.</strong> query할 때 셀 하나하나의 occupancy
                        만 확인하므로, query 사이에 바뀌는 맵에서도 동작한다.</li>
                    <li><strong>확장 수가 크게 준다.</strong> 스캔도 셀을 방문하지만, 셀 하나를
                        확인하는 비용은 큐 삽입보다 훨씬 싸다. 장애물이 빽빽하면 이점이 줄어 확장 수가
                        A*에 가까워진다.</li>
                    <li><strong>균일 비용 8-connected grid 전용</strong>이다. 셀마다 weight가 있거나
                        일반 그래프이면 대칭 논증이 성립하지 않는다.</li>
                </ul>}
            />
            <T
                en={<>
                    <p>
                        <strong>Where the time goes.</strong> JPS exchanges queue operations for
                        cell reads. A straight scan reads at most one line of the grid. A diagonal
                        scan starts two straight scans at every step, so a single diagonal jump on
                        an <InlineMath math="N \times N"/> grid can read <InlineMath math="O(N^2)"/>{" "}
                        cells. The table counts both kinds of work on the repository's benchmark
                        maps. A* examines up to eight neighbours per expansion, so its 108
                        expansions on maze01 already involve several hundred cell reads. JPS does
                        not read fewer cells there. It gains because 9 queue insertions replace 191.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>시간이 드는 곳.</strong> JPS는 큐 연산을 셀 읽기로 바꾼다. 직선 스캔은 많아야 grid의 한 줄을 읽는다.
                        대각 스캔은 한 걸음마다 직선 스캔을 두 번 하므로, <InlineMath math="N \times N"/> grid에서 대각 jump
                        한 번이 <InlineMath math="O(N^2)"/>개의 셀을 읽을 수 있다. 아래 표는 저장소의 벤치마크 맵에서 두 종류의 작업을
                        센 것이다. A*는 확장할 때마다 이웃을 여덟 개까지 확인하므로 maze01에서 108번 확장하는 동안 이미 셀을 수백 번 읽는다.
                        JPS가 읽는 셀이 더 적은 것은 아니다. 큐 삽입이 191번에서 9번으로 줄어드는 데서 이득이 생긴다.
                    </p>
                </>}
            />
            <table>
                <thead>
                <tr><th>{t("map", "맵")}</th><th>{t("A* expansions", "A* 확장")}</th><th>{t("A* queue insertions", "A* 큐 삽입")}</th><th>{t("JPS expansions", "JPS 확장")}</th><th>{t("JPS queue insertions", "JPS 큐 삽입")}</th><th>{t("JPS cell reads", "JPS 셀 읽기")}</th></tr>
                </thead>
                <tbody>
                <tr><td>open01</td><td>71</td><td>161</td><td>8</td><td>13</td><td>1253</td></tr>
                <tr><td>maze01</td><td>108</td><td>191</td><td>8</td><td>9</td><td>1137</td></tr>
                <tr><td>clutter01</td><td>69</td><td>136</td><td>18</td><td>28</td><td>1960</td></tr>
                <tr><td>dstar_trap01</td><td>160</td><td>276</td><td>8</td><td>9</td><td>1464</td></tr>
                </tbody>
            </table>

            <h2>{t("The Algorithm", "알고리즘")}</h2>
            <T
                en={<p>
                    The outer loop is the same as A*, and only the successor generation changes. The
                    start node has no incoming direction, so it scans all eight:
                </p>}
                ko={<p>
                    바깥 루프는 A*와 같고 successor를 만드는 부분만 다르다. 시작 노드는 들어온 방향이
                    없으므로 여덟 방향을 모두 스캔한다:
                </p>}
            />
            <Pseudocode code={`successors(u):
    for each direction d allowed by how u was reached:        # 1
        jp ← scan(u, d)                                       # 2
        if jp exists:  yield (jp, octile(u, jp))

scan(u, d):
    step from u along d while the move is legal:
        if cell = goal:  return cell                          # 3
        if straight d and an obstacle sits diagonally behind, # 4
           opening a free side cell:  return cell
        if diagonal d and (scan(cell, d_horizontal) or        # 5
                           scan(cell, d_vertical)):  return cell
    return none                                               # dead end`}/>
            <T
                en={<ol>
                    <li>Direction pruning. After a straight move, only the continuation and any forced
                    neighbors are allowed. After a diagonal move, the continuation and its
                        two orthogonal components are allowed. This keeps only diagonal-first paths.</li>
                    <li>One scan replaces many queue operations with a straight walk over cells.</li>
                    <li>The goal always ends a scan, because it must be reachable as a jump
                        target.</li>
                    <li>The forced-neighbor rule, in its no-corner-cutting variant. A turn is only
                        ever needed just past an obstacle corner.</li>
                    <li>Diagonal scans call straight scans, one level deep. A diagonal cell from which
                        a straight scan finds a jump point is where the path may have to branch.</li>
                </ol>}
                ko={<ol>
                    <li>방향 pruning. 직선 이동 뒤에는 같은 방향과 forced neighbor만 허용한다. 대각 이동
                        뒤에는 같은 방향과 두 직교 성분만 허용한다. 이 규칙으로 diagonal-first path만 남는다.</li>
                    <li>스캔 한 번이 여러 번의 큐 연산을 직선 순회로 대신한다.</li>
                    <li>목표에 닿으면 스캔은 항상 멈춘다. 목표도 jump 대상이 되어야 하기 때문이다.</li>
                    <li>forced neighbor 규칙(no-corner-cutting 변형). 꺾어야 하는 곳은 장애물
                        모서리를 막 지난 지점뿐이다.</li>
                    <li>대각 스캔은 직선 스캔을 한 단계만 호출한다. 직선 스캔에서 jump point가
                        발견되는 대각 셀이 경로가 갈라질 수 있는 지점이다.</li>
                </ol>}
            />

            <h2>{t("Why Pruning Preserves Optimality", "Pruning이 최적성을 보존하는 이유")}</h2>
            <T
                en={<>
                    <p>
                        The argument has two parts. First, among the cheapest paths there is always
                        one whose turns all lie at jump points. Second, the search never loses every
                        such path, even though it prunes directions according to the parent it
                        happened to record. Both parts use the no-corner-cutting convention, and
                        moves are described up to rotation and reflection.
                    </p>
                </>}
                ko={<>
                    <p>
                        증명은 두 부분이다. 첫째, 최소 비용 경로 중에는 꺾는 곳이 모두 jump point인 경로가 항상 있다. 둘째, 탐색은 우연히 기록된
                        부모에 따라 방향을 pruning하지만 그런 경로를 모두 잃는 일은 없다. 두 부분 모두 corner-cutting을 금지하는 규약을
                        쓰고, 이동은 회전과 반사를 구분하지 않고 적는다.
                    </p>
                </>}
            />
            <Proof title={t("Lemma (turning points are jump points)", "보조정리 (꺾는 곳은 jump point다)")}>
                <T
                    en={<>
                        <p>
                            <strong>Normalisation.</strong> Suppose a cheapest path moves E from{" "}
                            <InlineMath math="p"/> to <InlineMath math="x"/> and then NE to{" "}
                            <InlineMath math="z"/>. The second move is legal, so N of{" "}
                            <InlineMath math="x"/> is free. If N of <InlineMath math="p"/> is free as
                            well, the path <InlineMath math="p \to"/> NE <InlineMath math="\to"/> E also
                            reaches <InlineMath math="z"/>, legally and at equal cost. Exchange the two
                            moves whenever this is possible. Each exchange moves a diagonal move
                            earlier, so the process ends with a diagonal-first path. The numbers of
                            straight and diagonal moves do not change.
                        </p>
                        <p>
                            <strong>Possible turns.</strong> Consider two consecutive moves with
                            different directions on the normalised path.
                        </p>
                        <ul>
                            <li>
                                <em>Straight, then diagonal at 45°</em> (E, NE). The exchange was
                                impossible, so N of <InlineMath math="p"/> is blocked while N of{" "}
                                <InlineMath math="x"/> is free. This is exactly the forced-neighbour
                                test, and <InlineMath math="x"/> is a jump point by condition 2.
                            </li>
                            <li>
                                <em>Straight, then straight at 90°</em> (E, N). If N of{" "}
                                <InlineMath math="p"/> were free, the diagonal move from{" "}
                                <InlineMath math="p"/> to the end point would be legal and would cost{" "}
                                <InlineMath math="\sqrt{2}"/> instead of <InlineMath math="2"/>, so the
                                path would not be a cheapest path. Hence N of <InlineMath math="p"/> is
                                blocked, and <InlineMath math="x"/> is a jump point by condition 2.
                            </li>
                            <li>
                                <em>Diagonal, then straight at 45°</em> (NE, E). The straight segment
                                that starts at <InlineMath math="x"/> ends at the goal or at the next
                                turn. By the two cases above, that turn has a forced neighbour. The
                                straight probe from <InlineMath math="x"/> therefore finds a jump point,
                                and <InlineMath math="x"/> is a jump point by condition 3.
                            </li>
                            <li>
                                <em>All other turns</em> are impossible on a cheapest path. NE then SE
                                covers two columns at cost <InlineMath math="2\sqrt{2}"/>, and the cell
                                below the middle must be free for the second move, so the straight route
                                of cost <InlineMath math="2"/> is open. NE then S ends at E of{" "}
                                <InlineMath math="p"/>, which is one step of cost{" "}
                                <InlineMath math="1"/>. Sharper turns are worse.{" "}
                                <InlineMath math="\blacksquare"/>
                            </li>
                        </ul>
                    </>}
                    ko={<>
                        <p>
                            <strong>정규화.</strong> 최소 비용 경로가 <InlineMath math="p"/>에서 E로{" "}
                            <InlineMath math="x"/>에 간 다음 NE로 <InlineMath math="z"/>에 간다고 하자. 두 번째 이동이
                            가능하므로 <InlineMath math="x"/>의 N은 free다. <InlineMath math="p"/>의 N도 free이면{" "}
                            <InlineMath math="p \to"/> NE <InlineMath math="\to"/> E도 가능하고 같은 비용으로{" "}
                            <InlineMath math="z"/>에 도달한다. 이렇게 바꿀 수 있을 때마다 두 이동을 교환한다. 교환할 때마다 대각 이동이 앞으로
                            옮겨지므로 과정은 끝나고, 결과는 diagonal-first path다. 직선 이동과 대각 이동의 횟수는 변하지 않는다.
                        </p>
                        <p>
                            <strong>가능한 회전.</strong> 정규화한 경로에서 방향이 다른 두 연속 이동을 살펴본다.
                        </p>
                        <ul>
                            <li>
                                <em>직선 뒤에 45° 대각</em> (E, NE). 교환할 수 없었으므로 <InlineMath math="p"/>의 N은 막혀
                                있고 <InlineMath math="x"/>의 N은 free다. forced neighbour 검사와 정확히 같은 조건이므로{" "}
                                <InlineMath math="x"/>는 조건 2에 의해 jump point다.
                            </li>
                            <li>
                                <em>직선 뒤에 90° 직선</em> (E, N). <InlineMath math="p"/>의 N이 free라면{" "}
                                <InlineMath math="p"/>에서 끝점으로 가는 대각 이동이 가능하고 비용은 <InlineMath math="2"/>가
                                아니라 <InlineMath math="\sqrt{2}"/>다. 그러면 최소 비용 경로가 아니다. 따라서{" "}
                                <InlineMath math="p"/>의 N은 막혀 있고 <InlineMath math="x"/>는 조건 2에 의해 jump
                                point다.
                            </li>
                            <li>
                                <em>대각 뒤에 45° 직선</em> (NE, E). <InlineMath math="x"/>에서 시작하는 직선 구간은 목표나
                                다음 회전에서 끝난다. 위 두 경우에 의해 그 회전 지점에는 forced neighbour가 있다.{" "}
                                <InlineMath math="x"/>에서 직선으로 스캔하면 jump point가 나오므로{" "}
                                <InlineMath math="x"/>는 조건 3에 의해 jump point다.
                            </li>
                            <li>
                                <em>나머지 회전</em>은 최소 비용 경로에 나타날 수 없다. NE 다음 SE는 두 열을{" "}
                                <InlineMath math="2\sqrt{2}"/>로 지나는데, 두 번째 이동이 가능하려면 가운데 아래 셀이 free여야
                                하므로 비용이 <InlineMath math="2"/>인 직선 경로가 열려 있다. NE 다음 S는{" "}
                                <InlineMath math="p"/>의 E에서 끝나고, 이는 비용이 <InlineMath math="1"/>인 한 스텝이다.
                                더 크게 꺾는 회전은 더 나쁘다. <InlineMath math="\blacksquare"/>
                            </li>
                        </ul>
                    </>}
                />
            </Proof>
            <Proof title={t("Theorem (JPS returns a cheapest path)", "정리 (JPS는 최소 비용 경로를 반환한다)")}>
                <T
                    en={<>
                        <p>
                            Let <InlineMath math="g^*(x)"/> be the true cost from the start to{" "}
                            <InlineMath math="x"/>, and <InlineMath math="h"/> the octile distance,
                            which is consistent. Assume that the goal is reachable at cost{" "}
                            <InlineMath math="C^*"/>.
                        </p>
                        <p>
                            <strong>Claim.</strong> Until the goal is expanded, the queue contains a
                            node <InlineMath math="y"/> on some cheapest start–goal path with{" "}
                            <InlineMath math="g(y) = g^*(y)"/>.
                        </p>
                        <p>
                            <strong>Setup.</strong> The start is such a node at the beginning.
                            Afterwards, consider all pairs <InlineMath math="(x, \tau)"/> in which{" "}
                            <InlineMath math="x"/> is expanded with <InlineMath math="g(x) = g^*(x)"/>,{" "}
                            <InlineMath math="x"/> lies on a cheapest path, and{" "}
                            <InlineMath math="\tau"/> is a normalised cheapest path from{" "}
                            <InlineMath math="x"/> to the goal. Choose the pair with the fewest diagonal
                            moves in <InlineMath math="\tau"/>, and among those the one with the fewest
                            moves. Let <InlineMath math="d"/> be the first direction of{" "}
                            <InlineMath math="\tau"/>.
                        </p>
                        <p>
                            <strong>Case 1: <InlineMath math="d"/> is a natural or forced direction of{" "}
                            <InlineMath math="x"/>.</strong> The scan along <InlineMath math="d"/> stops
                            at or before the first turn of <InlineMath math="\tau"/>, by the lemma, or
                            at the goal. The resulting jump point <InlineMath math="y"/> lies on{" "}
                            <InlineMath math="\tau"/>, so it received{" "}
                            <InlineMath math="g(y) = g^*(x) + \text{distance} = g^*(y)"/>. If{" "}
                            <InlineMath math="y"/> is still in the queue, the claim holds. If{" "}
                            <InlineMath math="y"/> was expanded, and with <InlineMath math="g^*(y)"/>,
                            then <InlineMath math="y"/> and the rest of <InlineMath math="\tau"/> form a
                            pair with fewer moves and no more diagonal moves, which contradicts the
                            choice.
                        </p>
                        <p>
                            It remains to exclude that <InlineMath math="y"/> was expanded earlier with
                            a larger value. At that time <InlineMath math="x"/> was not yet expanded,
                            since otherwise <InlineMath math="g(y)"/> would have been correct. Follow
                            the parent chain from the start to <InlineMath math="x"/> and let{" "}
                            <InlineMath math="a"/> be the first node on it that was not expanded at that
                            time. Then <InlineMath math="a"/> was in the queue with{" "}
                            <InlineMath math="g(a) = g^*(a)"/>, and consistency along the path{" "}
                            <InlineMath math="a \to x \to y"/> gives
                        </p>
                    </>}
                    ko={<>
                        <p>
                            시작점에서 <InlineMath math="x"/>까지의 실제 비용을 <InlineMath math="g^*(x)"/>,
                            consistent한 octile 거리를 <InlineMath math="h"/>라 하자. 목표까지 비용{" "}
                            <InlineMath math="C^*"/>로 갈 수 있다고 가정한다.
                        </p>
                        <p>
                            <strong>주장.</strong> 목표가 확장되기 전까지, 큐에는 어떤 최소 비용 경로 위에 있으면서{" "}
                            <InlineMath math="g(y) = g^*(y)"/>인 노드 <InlineMath math="y"/>가 있다.
                        </p>
                        <p>
                            <strong>준비.</strong> 처음에는 시작점이 그런 노드다. 그 뒤에는 다음과 같은 쌍{" "}
                            <InlineMath math="(x, \tau)"/>를 모두 생각한다. <InlineMath math="x"/>는{" "}
                            <InlineMath math="g(x) = g^*(x)"/>로 확장되었고 최소 비용 경로 위에 있으며,{" "}
                            <InlineMath math="\tau"/>는 <InlineMath math="x"/>에서 목표로 가는 정규화된 최소 비용 경로다. 이
                            중 <InlineMath math="\tau"/>의 대각 이동이 가장 적은 쌍을 고르고, 여럿이면 이동 횟수가 가장 적은 것을 고른다.{" "}
                            <InlineMath math="\tau"/>의 첫 방향을 <InlineMath math="d"/>라 하자.
                        </p>
                        <p>
                            <strong>경우 1: <InlineMath math="d"/>가 <InlineMath math="x"/>의 natural 방향이나
                            forced 방향이다.</strong> 보조정리에 의해 <InlineMath math="d"/> 방향 스캔은{" "}
                            <InlineMath math="\tau"/>의 첫 회전이나 그 전에서, 또는 목표에서 멈춘다. 이렇게 얻은 jump point{" "}
                            <InlineMath math="y"/>는 <InlineMath math="\tau"/> 위에 있으므로{" "}
                            <InlineMath math="g(y) = g^*(x) + \text{거리} = g^*(y)"/>를 받았다.{" "}
                            <InlineMath math="y"/>가 아직 큐에 있으면 주장이 성립한다. <InlineMath math="y"/>가{" "}
                            <InlineMath math="g^*(y)"/>로 확장되었다면 <InlineMath math="y"/>와{" "}
                            <InlineMath math="\tau"/>의 나머지는 이동 횟수가 더 적고 대각 이동은 더 많지 않은 쌍이다. 이는 고른 방법에
                            모순이다.
                        </p>
                        <p>
                            <InlineMath math="y"/>가 더 큰 값으로 먼저 확장되었을 가능성을 배제해야 한다. 그때{" "}
                            <InlineMath math="x"/>는 아직 확장되지 않았다. 확장되었다면 <InlineMath math="g(y)"/>가 이미 옳은
                            값이었을 것이다. 시작점에서 <InlineMath math="x"/>까지의 부모 사슬에서 그 시점에 확장되지 않은 첫 노드를{" "}
                            <InlineMath math="a"/>라 하자. <InlineMath math="a"/>는{" "}
                            <InlineMath math="g(a) = g^*(a)"/>로 큐에 있었고, 경로{" "}
                            <InlineMath math="a \to x \to y"/>를 따라 consistency를 적용하면 다음이 성립한다.
                        </p>
                    </>}
                />
                <BlockMath math="f(a) \;=\; g^*(a) + h(a) \;\le\; g^*(y) + h(y) \;<\; g(y) + h(y)"/>
                <Terms items={[
                    ["a", <T en={<>first unexpanded node on the parent chain of <InlineMath math="x"/></>} ko={<><InlineMath math="x"/>의 부모 사슬에서 확장되지 않은 첫 노드</>}/>],
                    ["f(a)", <T en={<>key of <InlineMath math="a"/> in the queue</>} ko={<>큐에서 <InlineMath math="a"/>의 key</>}/>],
                    ["g^*(y),\\ g(y)", <T en={<>true cost of <InlineMath math="y"/>, and the larger value it supposedly had when expanded</>} ko={<><InlineMath math="y"/>의 실제 비용과, 확장될 때 가졌다고 가정한 더 큰 값</>}/>],
                    ["h", <T en={<>octile distance to the goal, with <InlineMath math="h(a) \le c^*(a, y) + h(y)"/>, where <InlineMath math="c^*"/> is the true cost between the two cells</>} ko={<>목표까지의 octile 거리. 두 셀 사이의 실제 비용을 <InlineMath math="c^*"/>라 하면 <InlineMath math="h(a) \le c^*(a, y) + h(y)"/>다</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            So <InlineMath math="a"/> would have been expanded before{" "}
                            <InlineMath math="y"/>, a contradiction.
                        </p>
                        <p>
                            <strong>Case 2: <InlineMath math="d"/> was pruned at{" "}
                            <InlineMath math="x"/>.</strong> Let <InlineMath math="x"/> have been
                            reached from its parent <InlineMath math="q"/> by a jump. The path through{" "}
                            <InlineMath math="q"/> and <InlineMath math="x"/> along{" "}
                            <InlineMath math="\tau"/> is a cheapest path, so directions pruned with
                            strict inequality cannot occur. What remains is a straight jump, say E,
                            followed by <InlineMath math="d ="/> NE with the cell NW of{" "}
                            <InlineMath math="x"/> free. No cell strictly between <InlineMath math="q"/>{" "}
                            and <InlineMath math="x"/> is a jump point, so none has a forced neighbour.
                            Working back from <InlineMath math="x"/>, the cells directly north of the
                            whole segment are free: if one were blocked and the next one free, the cell
                            beneath the free one would have a forced neighbour. The diagonal move can
                            therefore be exchanged back to <InlineMath math="q"/>, which gives a
                            cheapest path from <InlineMath math="q"/> that starts with NE and has the
                            same number of diagonal moves as <InlineMath math="\tau"/>. If NE is pruned
                            at <InlineMath math="q"/> too, repeat the step with the parent of{" "}
                            <InlineMath math="q"/>. The chain ends at the start, where nothing is
                            pruned, so some ancestor allows the direction. Case 1 applies to that
                            ancestor. The jump point <InlineMath math="y"/> it generates lies at least
                            one diagonal move further on, so the rest of the path has fewer diagonal
                            moves than <InlineMath math="\tau"/>. Either <InlineMath math="y"/> is in
                            the queue, or it contradicts the choice of the pair. This proves the claim.
                        </p>
                        <p>
                            <strong>Conclusion.</strong> When the goal is popped, its key is no larger
                            than the key of the node <InlineMath math="y"/> in the claim:
                        </p>
                    </>}
                    ko={<>
                        <p>
                            그러면 <InlineMath math="a"/>가 <InlineMath math="y"/>보다 먼저 확장되었어야 하므로 모순이다.
                        </p>
                        <p>
                            <strong>경우 2: <InlineMath math="d"/>가 <InlineMath math="x"/>에서
                            pruning되었다.</strong> <InlineMath math="x"/>는 부모 <InlineMath math="q"/>에서
                            jump로 도달했다. <InlineMath math="q"/>와 <InlineMath math="x"/>를 지나{" "}
                            <InlineMath math="\tau"/>로 이어지는 경로는 최소 비용 경로이므로, 엄격한 부등호로 pruning되는 방향은 나올 수
                            없다. 남는 것은 직선 jump(E라 하자) 뒤에 <InlineMath math="d ="/> NE가 오고{" "}
                            <InlineMath math="x"/>의 NW가 free인 경우다. <InlineMath math="q"/>와{" "}
                            <InlineMath math="x"/> 사이의 셀은 jump point가 아니므로 forced neighbour가 없다.{" "}
                            <InlineMath math="x"/>에서 거꾸로 따라가면 이 구간의 바로 북쪽 셀은 모두 free다. 막힌 셀 다음에 free 셀이
                            온다면 그 free 셀 아래의 셀에 forced neighbour가 생기기 때문이다. 따라서 대각 이동을{" "}
                            <InlineMath math="q"/>까지 앞으로 교환할 수 있고, <InlineMath math="q"/>에서 NE로 시작하며 대각
                            이동 횟수가 <InlineMath math="\tau"/>와 같은 최소 비용 경로를 얻는다. NE가{" "}
                            <InlineMath math="q"/>에서도 pruning된다면 <InlineMath math="q"/>의 부모에서 같은 과정을
                            되풀이한다. 부모 사슬은 아무것도 pruning하지 않는 시작점에서 끝나므로, 이 방향을 허용하는 조상이 있다. 그 조상에 경우 1을
                            적용한다. 생성되는 jump point <InlineMath math="y"/>는 대각 이동을 적어도 한 번 한 곳에 있으므로 남은
                            경로의 대각 이동은 <InlineMath math="\tau"/>보다 적다. <InlineMath math="y"/>가 큐에 있거나,
                            쌍을 고른 방법에 모순이 생긴다. 이로써 주장이 증명된다.
                        </p>
                        <p>
                            <strong>결론.</strong> 목표를 꺼낼 때 목표의 key는 주장에 나온 노드 <InlineMath math="y"/>의
                            key보다 크지 않다.
                        </p>
                    </>}
                />
                <BlockMath math="g(\text{goal}) \;=\; f(\text{goal}) \;\le\; f(y) \;=\; g^*(y) + h(y) \;\le\; C^*"/>
                <Terms items={[
                    ["C^*", t("cost of a cheapest path", "최소 비용 경로의 비용")],
                    ["y", <T en={<>the queued node of the claim. It lies on a cheapest path, and <InlineMath math="h"/> never overestimates the remaining cost</>} ko={<>주장에 나온 큐 안의 노드. 최소 비용 경로 위에 있고, <InlineMath math="h"/>는 남은 비용을 과대평가하지 않는다</>}/>],
                ]}/>
                <T
                    en={<>
                        <p>
                            Since <InlineMath math="g(\text{goal})"/> is the cost of a real path, it is
                            also at least <InlineMath math="C^*"/>, and equality follows.{" "}
                            <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                    ko={<>
                        <p>
                            <InlineMath math="g(\text{goal})"/>은 실제 경로의 비용이므로 <InlineMath math="C^*"/>{" "}
                            이상이기도 하다. 따라서 둘은 같다. <InlineMath math="\blacksquare"/>
                        </p>
                    </>}
                />
            </Proof>

            <h2>{t("Worked Example", "손으로 따라가는 예제")}</h2>
            <T
                en={<>
                    <p>
                        The map has 4 rows and 8 columns with one blocked cell at (2, 3), written as
                        (row, column). The start is (3, 0) and the goal is (0, 7). The offset is 3
                        rows and 7 columns, so with <InlineMath math="h"/> the octile distance,{" "}
                        <InlineMath math="f(\text{start}) = 4 + 3\sqrt{2} = 8.243"/>.
                    </p>
                </>}
                ko={<>
                    <p>
                        4행 8열 지도에 막힌 셀이 (2, 3) 하나 있다. 좌표는 (row, col)이다. 시작은 (3, 0), 목표는 (0, 7)이다. 3행
                        7열 떨어져 있으므로 octile 거리 <InlineMath math="h"/>로 계산한 시작점의 값은{" "}
                        <InlineMath math="f = 4 + 3\sqrt{2} = 8.243"/>이다.
                    </p>
                </>}
            />
            <ExampleGrid
                rows={["........", "........", "...#....", "........"]} start={[3, 0]} goal={[0, 7]}
                polylines={[
                    {points: [[0.5, 3.5], [4.5, 3.5], [7.5, 0.5]], tone: "path", label: t("jumps on the returned path", "반환된 경로의 jump")},
                    {points: [[0.5, 3.5], [2.5, 1.5], [4.5, 1.5]], tone: "accent", dashed: true, label: t("other jumps", "그 밖의 jump")},
                    {points: [[2.5, 1.5], [3.5, 0.5]], tone: "accent", dashed: true, label: t("jump to (0, 3)", "(0, 3)으로 가는 jump")},
                ]}
                caption={t("Jumps generated by the repository's JPS on the 4 × 8 example", "4 × 8 예제에서 저장소의 JPS가 만든 jump")}/>
            <T
                en={<>
                    <ol>
                        <li>
                            <strong>Expand (3, 0).</strong> All eight directions are scanned. Moving
                            E, the cells (3, 1), (3, 2), and (3, 3) have no forced neighbour. At (3,
                            4) the cell to the north, (2, 4), is free and the cell behind it, (2,
                            3), is blocked, so (3, 4) is a jump point with{" "}
                            <InlineMath math="g = 4"/>. Moving NE, (2, 1) finds nothing on its
                            probes. At (1, 2) the horizontal probe reaches (1, 4), whose south
                            neighbour (2, 4) is free with (2, 3) blocked behind it, so (1, 2) is a
                            jump point with <InlineMath math="g = 2\sqrt{2} = 2.828"/>. Moving N
                            leaves the map without a jump point.
                        </li>
                        <li>
                            <strong>Expand (3, 4)</strong>,{" "}
                            <InlineMath math="f = 4 + 3\sqrt{2} = 8.243"/>. The natural direction E
                            gives nothing. The forced directions are NE and N. NE runs through (2,
                            5) and (1, 6) and reaches the goal (0, 7), which gets{" "}
                            <InlineMath math="g = 4 + 3\sqrt{2} = 8.243"/>. N stops at (1, 4), whose
                            west neighbour (1, 3) is free with (2, 3) blocked behind, with{" "}
                            <InlineMath math="g = 6"/>.
                        </li>
                        <li>
                            <strong>Expand (1, 2)</strong>,{" "}
                            <InlineMath math="f = 2.828 + 4 + \sqrt{2} = 8.243"/>. E improves (1, 4)
                            to <InlineMath math="g = 4.828"/>. NE reaches (0, 3), from which a
                            horizontal probe finds the goal, with <InlineMath math="g = 4.243"/>.
                        </li>
                        <li>
                            <strong>Expand (1, 4)</strong>,{" "}
                            <InlineMath math="f = 4.828 + 2 + \sqrt{2} = 8.243"/>, and then{" "}
                            <strong>the goal</strong>.
                        </li>
                    </ol>
                </>}
                ko={<>
                    <ol>
                        <li>
                            <strong>(3, 0) 확장.</strong> 여덟 방향을 모두 스캔한다. E로 가면 (3, 1), (3, 2), (3,
                            3)에는 forced neighbour가 없다. (3, 4)에서는 북쪽 (2, 4)가 free이고 그 뒤쪽 (2, 3)이 막혀
                            있으므로 <InlineMath math="g = 4"/>인 jump point가 된다. NE로 가면 (2, 1)에서는 직선 스캔이
                            아무것도 찾지 못한다. (1, 2)에서는 수평 스캔이 (1, 4)에 닿는다. (1, 4)의 남쪽 (2, 4)는 free이고 그
                            뒤쪽 (2, 3)은 막혀 있다. 그래서 (1, 2)는{" "}
                            <InlineMath math="g = 2\sqrt{2} = 2.828"/>인 jump point다. N으로 가면 jump
                            point 없이 지도 밖으로 나간다.
                        </li>
                        <li>
                            <strong>(3, 4) 확장</strong>,{" "}
                            <InlineMath math="f = 4 + 3\sqrt{2} = 8.243"/>. natural 방향 E에서는 아무것도 나오지
                            않는다. forced 방향은 NE와 N이다. NE는 (2, 5), (1, 6)을 지나 목표 (0, 7)에 닿고{" "}
                            <InlineMath math="g = 4 + 3\sqrt{2} = 8.243"/>이 된다. N은 (1, 4)에서 멈춘다. 서쪽
                            (1, 3)이 free이고 뒤쪽 (2, 3)이 막혀 있기 때문이다. <InlineMath math="g = 6"/>이다.
                        </li>
                        <li>
                            <strong>(1, 2) 확장</strong>,{" "}
                            <InlineMath math="f = 2.828 + 4 + \sqrt{2} = 8.243"/>. E 방향에서 (1, 4)의 값을{" "}
                            <InlineMath math="g = 4.828"/>로 줄인다. NE는 (0, 3)에 닿는다. 여기서 수평으로 스캔하면 목표가
                            나온다. <InlineMath math="g = 4.243"/>이다.
                        </li>
                        <li>
                            <strong>(1, 4) 확장</strong>,{" "}
                            <InlineMath math="f = 4.828 + 2 + \sqrt{2} = 8.243"/>. 이어서{" "}
                            <strong>목표</strong>를 확장하고 끝난다.
                        </li>
                    </ol>
                </>}
            />
            <T
                en={<>
                    <p>
                        JPS expands 5 nodes. On the same map A* expands 13 and Dijkstra 31, and all
                        three return cost 8.243. Every node in this example has the same{" "}
                        <InlineMath math="f"/>, which is the situation in which A* suffers most from
                        symmetry.
                    </p>
                </>}
                ko={<>
                    <p>
                        JPS는 노드 5개를 확장한다. 같은 지도에서 A*는 13개, Dijkstra는 31개를 확장하고 비용은 모두 8.243이다. 이 예제의
                        노드는 <InlineMath math="f"/>가 모두 같은데, 대칭 경로 때문에 A*의 확장이 가장 많이 늘어나는 상황이다.
                    </p>
                </>}
            />

            <h2>{t("When the Assumptions Do Not Hold", "가정이 성립하지 않는 경우")}</h2>
            <T
                en={<>
                    <p>
                        <strong>Non-uniform cell costs.</strong> Pruning assumes that the two-move
                        detours in a <InlineMath math="3 \times 3"/> block can be compared by
                        counting moves. With a costmap that charges more near obstacles,{" "}
                        <InlineMath math="p \to"/> N <InlineMath math="\to"/> NE and{" "}
                        <InlineMath math="p \to x \to"/> NE no longer cost the same, and the pruned
                        one may be the cheaper of the two. JPS then returns a path that is optimal
                        for the uniform grid and not for the costmap. Planning on an inflated
                        costmap with graded costs calls for A*, while JPS suits a binary map in
                        which inflation only marks cells as blocked.
                    </p>
                    <p>
                        <strong>A different corner rule.</strong> The forced-neighbour test belongs
                        to one corner convention. The 2011 rules on a grid that forbids
                        corner-cutting would propose illegal diagonal moves and miss the 90° turns
                        described in the lemma. Changing the motion rule of the map therefore
                        requires changing the test as well.
                    </p>
                    <p>
                        <strong>Little symmetry.</strong> In narrow or cluttered maps nearly every
                        cell is next to an obstacle corner, jumps are short, and the scans are pure
                        overhead. On clutter01 JPS still expands 18 nodes against 69, but it reads
                        1,960 cells to do so.
                    </p>
                </>}
                ko={<>
                    <p>
                        <strong>셀마다 비용이 다른 경우.</strong> pruning은 <InlineMath math="3 \times 3"/> 블록
                        안의 두 스텝 우회로를 이동 횟수로 비교할 수 있다고 가정한다. 장애물 근처에 더 큰 비용을 매기는 costmap에서는{" "}
                        <InlineMath math="p \to"/> N <InlineMath math="\to"/> NE와{" "}
                        <InlineMath math="p \to x \to"/> NE의 비용이 달라지고, pruning된 쪽이 더 쌀 수도 있다. 이때
                        JPS가 반환하는 경로는 균일 grid에서 최적일 뿐 costmap에서는 최적이 아니다. 단계적인 비용이 있는 inflated
                        costmap에는 A*를 쓰고, inflation이 셀을 막힌 것으로만 표시하는 이진 지도에는 JPS를 쓸 수 있다.
                    </p>
                    <p>
                        <strong>corner 규칙이 다른 경우.</strong> forced neighbour 검사는 특정한 corner 규약에 맞춰져
                        있다. corner-cutting을 금지하는 grid에 2011년 규칙을 그대로 쓰면 허용되지 않는 대각 이동을 만들고, 보조정리에 나온
                        90° 회전을 놓친다. 지도의 이동 규칙을 바꾸면 검사도 함께 바꿔야 한다.
                    </p>
                    <p>
                        <strong>대칭이 적은 경우.</strong> 좁거나 장애물이 빽빽한 맵에서는 거의 모든 셀이 장애물 모서리 옆에 있다. jump가
                        짧아지고 스캔은 부담만 된다. clutter01에서 JPS의 확장은 18개로 A*의 69개보다 여전히 적지만, 그동안 셀을 1,960번
                        읽는다.
                    </p>
                </>}
            />

            <h2>Demo</h2>
            <T
                en={<p>
                    An open hall has many symmetric paths. Turn on the overlay of A* expansions to compare. The gray
                    region is every cell A* expands, and the indigo dots are the cells JPS expands. The
                    long straight tree edges are jumps, and most of them end next to obstacle corners.
                    If you add more obstacles, the two counts get closer, because dense maps have
                    little symmetry.
                </p>}
                ko={<p>
                    넓은 홀에는 대칭 경로가 많다. A* 확장 영역 overlay를 켜서 비교할 수 있다. 회색 영역이 A*가
                    확장하는 셀이고 남색 점이 JPS가 확장하는 셀이다. 길게 뻗은 트리 선은 jump이며,
                    대부분 장애물 모서리 옆에서 끝난다. 장애물을 더 그리면 두 수치가 가까워진다.
                    빽빽한 맵에는 대칭 경로가 적기 때문이다.
                </p>}
            />
            <JpsSandbox/>
            <TraceReplay algo="jps" maps={["open01", "maze01"]} label={t(
                "Traces recorded from the repository's JPS demo. It expands 8 nodes on each map, where A* expands 71 (open01) and 108 (maze01)",
                "저장소의 JPS demo를 실행해 기록한 trace. 두 맵에서 각각 8개 노드를 확장한다. A*는 71개(open01), 108개(maze01)를 확장한다",
            )}/>

            <h2>Implementation</h2>
            <T
                en={<p>
                    The implementation is the A* loop plus <code>scan</code> and the direction
                    pruning. The cost of a successor edge is the octile distance of the whole jump, not
                    of a single step.
                </p>}
                ko={<p>
                    구현은 A* 루프에 <code>scan</code>과 방향 pruning을 더한 것이다. successor edge의
                    비용은 한 스텝이 아니라 jump 전체의 octile 거리다.
                </p>}
            />
            <CodeTabs
                tabs={[
                    {
                        label: "python",
                        lang: "python",
                        files: [{
                            name: "python/navigation/global_planning/search/jps.py",
                            code: jpsPy,
                            href: `${REPO}/python/navigation/global_planning/search/jps.py`,
                        }],
                    },
                    {
                        label: "c++",
                        lang: "cpp",
                        files: [{
                            name: "cpp/src/global_planning/search/jps.cpp",
                            code: jpsCpp,
                            href: `${REPO}/cpp/src/global_planning/search/jps.cpp`,
                        }],
                    },
                ]}
                caption={t(
                    "The complete JPS implementation",
                    "JPS 전체 구현",
                )}
            />

            <h2>References</h2>
            <ol>
                <li>
                    D. Harabor, A. Grastien,{" "}
                    <a href="https://doi.org/10.1609/aaai.v25i1.7994" target="_blank"
                       rel="noopener noreferrer">
                        <em>Online Graph Pruning for Pathfinding on Grid Maps</em>
                    </a>,
                    AAAI Conference on Artificial Intelligence, 2011.
                </li>
                <li>
                    D. Harabor, A. Grastien,{" "}
                    <a href="https://doi.org/10.1609/icaps.v24i1.13633"
                       target="_blank" rel="noopener noreferrer">
                        <em>Improving Jump Point Search</em>
                    </a>,
                    International Conference on Automated Planning and Scheduling (ICAPS), 2014.
                </li>
            </ol>
        </>
    )
}

export default Jps
