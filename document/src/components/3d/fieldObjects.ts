import * as THREE from "three"
import {Ground, Layer, strip, XY} from "./Field"

// Field의 층을 three.js 물체로 바꾼다.

const material = (color: string, opacity = 1, tinted = false) => new THREE.MeshBasicMaterial({
    color: tinted ? 0xffffff : color, transparent: opacity < 1, opacity, side: THREE.DoubleSide,
    // 같은 높이에서 겹친 조각을 한 번만 칠해, 반투명한 선의 이음매가 진해지지 않게 한다.
    depthFunc: THREE.LessDepth,
})

export const paintable = (mesh: THREE.Mesh): THREE.MeshBasicMaterial => mesh.material as THREE.MeshBasicMaterial

const instances = (
    shape: THREE.BufferGeometry, look: THREE.Material, count: number, tints: string[] | undefined,
    put: (i: number, m: THREE.Matrix4) => void,
) => {
    const mesh = new THREE.InstancedMesh(shape, look, count)
    const [m, c] = [new THREE.Matrix4(), new THREE.Color()]
    for (let i = 0; i < count; i++) {
        put(i, m.identity())
        mesh.setMatrixAt(i, m)
        if (tints) mesh.setColorAt(i, c.set(tints[i]))
    }
    mesh.frustumCulled = false
    return mesh
}

// 삼각형을 모아 물체 하나로 만든다.
class Sheet {
    private position: number[] = []
    private color: number[] = []
    private ink = new THREE.Color()

    constructor(private tinted: boolean) {}

    polygon(points: XY[], tint?: string) {
        if (this.tinted && tint) this.ink.set(tint)
        for (let i = 1; i < points.length - 1; i++) {
            for (const [x, y] of [points[0], points[i], points[i + 1]]) {
                this.position.push(x, y, 0)
                if (this.tinted) this.color.push(this.ink.r, this.ink.g, this.ink.b)
            }
        }
    }

    stroke(a: XY, b: XY, width: number, tint?: string) {
        this.polygon(strip(a, b, width), tint)
    }

    mesh(color: string, opacity?: number) {
        const shape = new THREE.BufferGeometry()
        shape.setAttribute("position", new THREE.Float32BufferAttribute(this.position, 3))
        const look = material(color, opacity, this.tinted)
        if (this.tinted) {
            shape.setAttribute("color", new THREE.Float32BufferAttribute(this.color, 3))
            look.vertexColors = true
        }
        const mesh = new THREE.Mesh(shape, look)
        mesh.frustumCulled = false
        return mesh
    }
}

const joint = ([x, y]: XY, width: number): XY[] => Array.from({length: 10}, (_, k): XY => [
    x + width / 2 * Math.cos(k * Math.PI / 5), y + width / 2 * Math.sin(k * Math.PI / 5),
])

const line = ({points, width, dash, tints, color, opacity}: Extract<Layer, {kind: "line"}>) => {
    const sheet = new Sheet(Boolean(tints))
    let walked = 0
    for (let i = 1; i < points.length; i++) {
        const [a, b] = [points[i - 1], points[i]]
        const tint = tints?.[i]
        if (!dash) {
            sheet.stroke(a, b, width, tint)
            sheet.polygon(joint(b, width), tint)
            continue
        }
        // 무늬가 꼭짓점을 넘어 이어지도록 지금까지의 길이를 센다.
        const length = Math.hypot(b[0] - a[0], b[1] - a[1])
        const period = dash[0] + dash[1]
        const on = (s: number): XY => [a[0] + (b[0] - a[0]) * s / length, a[1] + (b[1] - a[1]) * s / length]
        for (let k = Math.floor(walked / period); length > 0 && k * period < walked + length; k++) {
            const from = Math.max(0, k * period - walked)
            const to = Math.min(length, k * period + dash[0] - walked)
            if (to > from) sheet.stroke(on(from), on(to), width, tint)
        }
        walked += length
    }
    if (!dash && points.length > 1) sheet.polygon(joint(points[0], width), tints?.[1])
    return sheet.mesh(color, opacity)
}

const cells = (layer: Extract<Layer, {kind: "cells"}>, g: Ground) => {
    const {height, opacity = 1, tints, color} = layer
    const solid = height !== undefined
    const shape = solid ? new THREE.BoxGeometry(1, 1, 1).translate(0, 0, 0.5) : new THREE.PlaneGeometry(1, 1)
    const look = solid
        ? new THREE.MeshStandardMaterial({
            color: tints ? 0xffffff : color, roughness: 0.75, metalness: 0.05, transparent: opacity < 1, opacity,
            depthWrite: opacity === 1,
        })
        : material(color, opacity, Boolean(tints))
    const mesh = instances(shape, look, layer.cells.length, tints, (i, m) => {
        const [row, col] = layer.cells[i]
        const tall = Array.isArray(height) ? height[i] : height ?? 1
        m.makeScale(g.resolution, g.resolution, Math.max(tall, 1e-4)).setPosition(
            g.origin[0] + (col + 0.5) * g.resolution, g.origin[1] + (g.height - row - 0.5) * g.resolution, 0)
    })
    mesh.castShadow = mesh.receiveShadow = solid && opacity === 1
    return mesh
}

const flag = ({at, size, color}: Extract<Layer, {kind: "flag"}>) => {
    const group = new THREE.Group()
    const look = new THREE.MeshStandardMaterial({color, roughness: 0.6, side: THREE.DoubleSide})
    const base = new THREE.Mesh(new THREE.CylinderGeometry(0.34 * size, 0.34 * size, 0.05 * size, 32).rotateX(Math.PI / 2), look)
    const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.035 * size, 0.035 * size, 1.1 * size, 8)
        .rotateX(Math.PI / 2).translate(0, 0, 0.55 * size), look)
    const cloth = new THREE.BufferGeometry()
    cloth.setAttribute("position", new THREE.Float32BufferAttribute(
        [0, 0, 1.1 * size, 0, 0, 0.7 * size, 0.5 * size, 0, 0.9 * size], 3))
    cloth.computeVertexNormals()
    group.add(base, pole, new THREE.Mesh(cloth, look))
    group.children.forEach((o) => { o.castShadow = true })
    group.position.set(at[0], at[1], 0)
    return group
}

export const fieldObject = (layer: Layer, ground: Ground): THREE.Object3D => {
    const {color, opacity} = layer
    switch (layer.kind) {
        case "cells":
            return cells(layer, ground)
        case "line":
            return line(layer)
        case "segments": {
            const sheet = new Sheet(false)
            for (const [a, b] of layer.pairs) sheet.stroke(a, b, layer.width)
            return sheet.mesh(color, opacity)
        }
        case "areas": {
            const sheet = new Sheet(false)
            for (const p of layer.polygons) sheet.polygon(p)
            return sheet.mesh(color, opacity)
        }
        case "dots":
            return instances(new THREE.SphereGeometry(layer.radius, 10, 6), material(color, opacity, Boolean(layer.tints)),
                layer.points.length, layer.tints, (i, m) => m.setPosition(layer.points[i][0], layer.points[i][1], 0))
        case "posts": {
            const shape = new THREE.CylinderGeometry(layer.radius, layer.radius, layer.height, 16)
                .rotateX(Math.PI / 2).translate(0, 0, layer.height / 2)
            const mesh = instances(shape, new THREE.MeshStandardMaterial({color, roughness: 0.6, transparent: opacity !== undefined, opacity}),
                layer.points.length, undefined, (i, m) => m.setPosition(layer.points[i][0], layer.points[i][1], 0))
            mesh.castShadow = true
            return mesh
        }
        case "flag":
            return flag(layer)
    }
}

// 바닥과 눈금. 셀이 아주 많은 지도에서는 눈금이 잡음이 되므로 뺀다.
export const floorGrid = (g: Ground) => {
    const [sx, sy] = [g.width * g.resolution, g.height * g.resolution]
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(sx, sy), new THREE.MeshBasicMaterial())
    floor.position.set(g.origin[0] + sx / 2, g.origin[1] + sy / 2, 0)
    const ends: number[] = []
    if (Math.max(g.width, g.height) <= 36) {
        for (let c = 0; c <= g.width; c++) ends.push(c * g.resolution, 0, 0, c * g.resolution, sy, 0)
        for (let r = 0; r <= g.height; r++) ends.push(0, r * g.resolution, 0, sx, r * g.resolution, 0)
    }
    const shape = new THREE.BufferGeometry()
    shape.setAttribute("position", new THREE.Float32BufferAttribute(ends, 3))
    const ink = new THREE.LineBasicMaterial()
    const lines = new THREE.LineSegments(shape, ink)
    lines.position.set(g.origin[0], g.origin[1], 0.0002 * Math.max(sx, sy))
    const group = new THREE.Group()
    group.add(floor, lines)
    return {
        group,
        paint: (surface: string, border: string) => {
            floor.material.color.set(surface)
            ink.color.set(border)
        },
    }
}
