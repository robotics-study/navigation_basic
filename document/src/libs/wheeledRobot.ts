import * as THREE from "three"
import {loadRobot} from "./robotModel"

const MODEL = "husky"

// 바퀴 네 개로 달리는 로봇. 0번 body가 몸체이고 나머지는 바퀴다. 바퀴는 몸체가 움직인 만큼 굴린다.
export class WheeledRobot {
    readonly group = new THREE.Group()
    x = 0
    y = 0
    yaw = 0
    private readonly wheels: THREE.Group[]
    private readonly length: number         // 원래 모델의 길이(m)
    private readonly look: Array<{mesh: THREE.Mesh; own: THREE.MeshStandardMaterial; factory: THREE.Color}> = []

    private constructor(bodies: THREE.Group[]) {
        this.group.add(...bodies)
        this.wheels = bodies.slice(1)
        this.length = new THREE.Box3().setFromObject(this.group).getSize(new THREE.Vector3()).x
        this.group.traverse((o) => {
            if (o instanceof THREE.Mesh) this.look.push({mesh: o, own: o.material, factory: o.material.color.clone()})
        })
    }

    static async load(): Promise<WheeledRobot> {
        return new WheeledRobot(await loadRobot(MODEL))
    }

    // 색을 주면 노란 도장만 그 색으로 바꾸고, ghost이면 로봇 전체를 그 색으로 비쳐 보이게 한다.
    paint(color: string | undefined, ghost = false) {
        for (const {mesh, own, factory} of this.look) {
            const painted = Math.min(factory.r, factory.g) > 3 * factory.b
            own.color.copy(factory)
            if (color && (ghost || painted)) own.color.set(color)
            own.transparent = ghost
            own.opacity = ghost ? 0.45 : 1
            own.depthWrite = !ghost
            mesh.castShadow = !ghost
            mesh.renderOrder = ghost ? 950 : 0
        }
    }

    place(x: number, y: number, yaw: number, length: number) {
        const scale = length / this.length
        const ahead = (x - this.x) * Math.cos(yaw) + (y - this.y) * Math.sin(yaw)
        const turn = Math.atan2(Math.sin(yaw - this.yaw), Math.cos(yaw - this.yaw))
        for (const wheel of this.wheels) {
            const {y: side, z: radius} = wheel.position
            wheel.rotation.y += (ahead / scale - turn * side) / radius
        }
        Object.assign(this, {x, y, yaw})
        this.group.position.set(x, y, 0)
        this.group.rotation.z = yaw
        this.group.scale.setScalar(scale)
    }
}
