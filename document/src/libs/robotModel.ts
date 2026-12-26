import * as THREE from "three"
import {toCreasedNormals} from "three/examples/jsm/utils/BufferGeometryUtils.js"
import {resolvePath} from "./url"

// tools/web_export/pack_robot.py가 쓴 로봇 mesh 파일을 읽는다. 맨 앞 4바이트가 JSON 헤더의 길이이고, 그 뒤에
// mesh마다 16비트로 양자화한 꼭짓점과 삼각형 번호가 이어진다.
interface Header {
    bodies: string[]
    rest?: Array<[number, number, number]>      // body가 처음 놓이는 자리. 시뮬레이터가 자세를 주는 로봇에는 없다
    geoms: Array<{body: number; mesh: string; color: number[]; pos: number[]; quat: number[]}>
    meshes: Record<string, {offset: number; vertices: number; triangles: number; low: number[]; size: number}>
}

const cache = new Map<string, Promise<ArrayBuffer>>()

export const robotFile = async (name: string): Promise<Response> => {
    const res = await fetch(resolvePath(`robots/${name}`))
    if (!res.ok) throw new Error(`robots/${name}: HTTP ${res.status}`)
    return res
}

const download = (name: string): Promise<ArrayBuffer> => {
    const file = cache.get(name) ?? robotFile(`${name}.bin`).then((res) => res.arrayBuffer())
    cache.set(name, file)
    return file
}

// body마다 Group 하나를 돌려준다. 순서는 시뮬레이터의 body 번호와 같고 world는 빠져 있다.
export async function loadRobot(name: string): Promise<THREE.Group[]> {
    const file = await download(name)
    const length = new DataView(file).getUint32(0, true)
    const header: Header = JSON.parse(new TextDecoder().decode(new Uint8Array(file, 4, length)))
    const geometries: Record<string, THREE.BufferGeometry> = {}
    for (const [mesh, {offset, vertices, triangles, low, size}] of Object.entries(header.meshes)) {
        const start = 4 + length + offset
        const packed = new Uint16Array(file.slice(start, start + vertices * 6))
        const index = new Uint16Array(file.slice(start + vertices * 6, start + vertices * 6 + triangles * 6))
        const position = Float32Array.from(packed, (x, i) => low[i % 3] + x / 65535 * size)
        const indexed = new THREE.BufferGeometry()
        indexed.setAttribute("position", new THREE.BufferAttribute(position, 3))
        indexed.setIndex(new THREE.BufferAttribute(index, 1))
        // 곡면은 매끄럽게, 부품의 모서리는 또렷하게 보이도록 꺾인 각도에 따라 법선을 나눈다.
        geometries[mesh] = toCreasedNormals(indexed, Math.PI / 5)
        indexed.dispose()
    }
    const bodies = header.bodies.map((_, b) => {
        const body = new THREE.Group()
        body.position.fromArray(header.rest?.[b] ?? [0, 0, 0])
        return body
    })
    for (const g of header.geoms) {
        const material = new THREE.MeshStandardMaterial({
            color: new THREE.Color(...(g.color as [number, number, number])), roughness: 0.55, metalness: 0.15,
        })
        const mesh = new THREE.Mesh(geometries[g.mesh], material)
        mesh.position.fromArray(g.pos)
        mesh.quaternion.set(g.quat[1], g.quat[2], g.quat[3], g.quat[0])
        mesh.castShadow = true
        bodies[g.body - 1].add(mesh)
    }
    return bodies
}
