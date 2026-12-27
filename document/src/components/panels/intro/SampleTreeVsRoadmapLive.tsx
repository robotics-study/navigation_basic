import {useMemo} from "react";
import CanvasFigure, {modalCanvasSize} from "../../CanvasFigure";
import DualReplay from "./DualReplay";
import {runRRT} from "../../../libs/algorithms/rrt";
import {runPRM} from "../../../libs/algorithms/prm";
import {buildGridTimeline} from "../../../libs/trace/timeline";
import {emptyGrid, GridMap} from "../../../libs/grid";
import {Point} from "../../../libs/algorithms/sampling_space";
import {useTr} from "../../../libs/i18n";

// 같은 맵·같은 sample원에서 두 방식이 자란다: RRT는 시작점에서 트리 하나를 뻗어
// 목표에 닿자마자 멈추고(단일 query), PRM은 공간 전체에 sample을 뿌려 이웃끼리 촘촘히
// 이은 roadmap을 세운 뒤 그 위에서 최단 경로를 뽑는다(다중 query). 실제 저장소 미러
// 엔진을 브라우저에서 그대로 돌린다.
// seed 1 실측(24×24, 두 블록): RRT 트리 154edge 첫 경로 37.41(삐죽함),
// PRM 180sample roadmap 1185edge 경로 28.78.
const N = 24;

function twoBlockMap(): GridMap {
    const map = emptyGrid("tree_vs_roadmap", N, N)
    const block = (r0: number, r1: number, c0: number, c1: number) => {
        for (let r = r0; r <= r1; r++) for (let c = c0; c <= c1; c++) map.occupied[r * N + c] = true
    }
    block(10, 13, 6, 8)
    block(6, 9, 15, 17)
    return map
}

const START: Point = [2.5, 2.5];
const GOAL: Point = [21.5, 21.5];

const Scene = ({panel = 340}: {panel?: number}) => {
    const map = useMemo(() => twoBlockMap(), [])
    const rrt = useMemo(
        () => buildGridTimeline(runRRT({
            map, start: START, goal: GOAL, maxIterations: 1500, stepSize: 1.5,
            goalBias: 0.05, goalTolerance: 0.7, seed: 1,
        })),
        [map],
    )
    const prm = useMemo(
        () => buildGridTimeline(runPRM({
            map, start: START, goal: GOAL, numSamples: 180, connectionRadius: 4, seed: 1,
        })),
        [map],
    )
    const t = useTr()
    return (
        <DualReplay
            panel={panel}
            left={{label: "RRT  ·  tree", map, timeline: rrt,
                   start: [START[0], START[1]], goal: [GOAL[0], GOAL[1]], showTree: true}}
            right={{label: "PRM  ·  roadmap", map, timeline: prm,
                    start: [START[0], START[1]], goal: [GOAL[0], GOAL[1]], showTree: true}}
            caption={t(
                "RRT stops as soon as one branch reaches the goal, and its path is jagged (cost 37.41). PRM first connects 180 samples into a roadmap and finds a straighter path on it (28.78). RRT answers one query, while a roadmap can be reused for many.",
                "RRT는 가지 하나가 목표에 닿으면 멈추고, 경로는 들쭉날쭉하다(비용 37.41). PRM은 sample 180개를 먼저 roadmap으로 잇고 그 위에서 더 곧은 경로(28.78)를 찾는다. RRT는 query 하나에 답하고, roadmap은 여러 query에 다시 쓸 수 있다.",
            )}
        />
    )
}

const SampleTreeVsRoadmapLive = () => {
    const t = useTr()
    return <CanvasFigure
        label={t(
            "Two ways to connect random samples on the same map. A tree grows from the start until it reaches the goal, and a roadmap first connects every sample to its neighbors",
            "같은 맵에서 무작위 sample을 잇는 두 방식. 트리는 시작점에서 목표에 닿을 때까지 자라고, roadmap은 모든 sample을 먼저 이웃과 잇는다",
        )}
        tight bodyClassName="w-fit" className="w-full"
        modal={<Scene panel={Math.min(modalCanvasSize(2).width / 2 - 12, 560)}/>}
    >
        <Scene panel={340}/>
    </CanvasFigure>
}

export default SampleTreeVsRoadmapLive
