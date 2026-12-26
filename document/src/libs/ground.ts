import {Ground, Layer, RowCol} from "../components/3d/Field";
import {GridMap} from "./grid";

export const groundOf = (map: GridMap): Ground => ({
    width: map.width, height: map.height, resolution: map.resolution, origin: [map.originX, map.originY],
})

// 벽은 뒤쪽 셀을 가리지 않을 만큼만 낮게 세운다.
const WALL = 0.3

export const wallLayer = (map: GridMap, occupied: boolean[], color: string): Layer & {kind: "cells"} => ({
    kind: "cells", height: WALL * map.resolution, color,
    cells: occupied.flatMap((full, i): RowCol[] => full ? [[Math.floor(i / map.width), i % map.width]] : []),
})
