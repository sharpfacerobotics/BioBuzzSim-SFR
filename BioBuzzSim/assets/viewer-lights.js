// Included in the desktop hub and satellite alongside camera/floodlights.mjs.
// RobotManager.root uses field coordinates. Parenting the targets to the same
// group as their emitters keeps the beam directions fixed to the intake cover.
class BioBuzzLights {
    static slots = Object.values(bioBuzzColors);
    group = new Group();
    lights = [];

    constructor(manager) {
        const p = bioBuzzLamp;
        for (const y of [-p.y, p.y]) {
            const beam = new SpotLight(0xffffff, 0, p.range, p.angle, p.penumbra, 2);
            const spill = new PointLight(0xffffff, 0, p.spillRange, 2);
            beam.position.set(p.x, y, p.z);
            spill.position.copy(beam.position);
            beam.target.position.set(p.x + p.forward, y, p.z + p.up);
            beam.castShadow = manager.mode === "cinematic";
            beam.shadow.camera.near = .012;
            beam.shadow.mapSize.set(512, 512);
            beam.shadow.bias = -.00025;
            beam.shadow.normalBias = .002;
            this.group.add(beam, beam.target, spill);
            this.lights.push(beam, spill);
        }
        manager.root.add(this.group);
    }

    static update(manager, object, config) {
        const pose = object.poses[0]?.pose;
        if (!pose || config?.name !== "SFR BioBuzz Sim" || object.type !== "robot" ||
            manager.hideRobotModels || object.components.length < 23) {
            manager.bioBuzzLights?.dispose();
            manager.bioBuzzLights = null;
            return;
        }
        const rig = manager.bioBuzzLights ??= new BioBuzzLights(manager);
        rig.group.position.set(...pose.translation);
        rig.group.quaternion.copy(rotation3dToQuaternion(pose.rotation));
        // Dark lenses are parked four metres below the lit position. Fail
        // dark on incomplete logs, including an array of identity poses.
        const rgb = BioBuzzLights.slots.find((_, i) =>
            Math.abs(object.components[13 + i]?.pose?.translation[2] - .227775) < .002);
        for (const light of rig.lights) {
            if (rgb) light.color.setRGB(...rgb);
            light.intensity = rgb ? (light.isSpotLight ? bioBuzzLamp.beam : bioBuzzLamp.spill) : 0;
        }
    }

    dispose() {
        this.group.removeFromParent();
        for (const light of this.lights) light.dispose();
    }
}
