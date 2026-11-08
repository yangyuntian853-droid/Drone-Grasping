import * as THREE from './vendor/three.module.js';
import { OrbitControls } from './vendor/OrbitControls.js';

export function createSceneView(container) {
    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.setClearColor(0x0b1720);
    renderer.shadowMap.enabled = true;
    container.appendChild(renderer.domElement);
    renderer.domElement.setAttribute('aria-label', '可旋转缩放的三维仿真场景');
    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(42, 1, 0.01, 30);
    camera.up.set(0, 0, 1);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.minDistance = 0.25;
    controls.maxDistance = 10;
    const home = () => {
        camera.position.set(2.5, -3.8, 2.4);
        controls.target.set(-0.1, 0, 0.9);
        controls.update();
    };
    home();
    scene.add(new THREE.AmbientLight(0xffffff, 1.7));
    const light = new THREE.DirectionalLight(0xffffff, 2.5);
    light.position.set(1, -3, 5);
    light.castShadow = true;
    light.shadow.mapSize.set(1024, 1024);
    light.shadow.camera.left = -3;
    light.shadow.camera.right = 3;
    light.shadow.camera.top = 3;
    light.shadow.camera.bottom = -3;
    light.shadow.bias = -0.0002;
    scene.add(light);
    const grid = new THREE.GridHelper(6, 24, 0x496575, 0x263b48);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = 0.002;
    scene.add(grid);
    const axes = new THREE.AxesHelper(0.3);
    axes.position.set(-1, -0.5, 0.01);
    scene.add(axes);
    const bodies = new THREE.Group();
    scene.add(bodies);
    let signature = '';
    const rotation = new THREE.Matrix4();

    function shape(item) {
        const [x, y, z] = item.size;
        switch (item.type) {
            case 'box': return new THREE.BoxGeometry(2*x, 2*y, 2*z);
            case 'plane': return new THREE.PlaneGeometry(2*x || 6, 2*y || 6);
            case 'sphere': return new THREE.SphereGeometry(x, 24, 16);
            case 'capsule':
                return new THREE.CapsuleGeometry(x, 2*y, 8, 16).rotateX(Math.PI/2);
            case 'cylinder':
                return new THREE.CylinderGeometry(x, x, 2*y, 32).rotateX(Math.PI/2);
            default: throw new Error(`暂不支持三维几何 ${item.type}`);
        }
    }

    const prediction = new THREE.Line(new THREE.BufferGeometry(),
        new THREE.LineBasicMaterial({ color: 0x50dec0 }));
    const trace = new THREE.Line(new THREE.BufferGeometry(),
        new THREE.LineBasicMaterial({ color: 0x957647 }));
    scene.add(prediction, trace);
    const contact = new THREE.Mesh(new THREE.SphereGeometry(0.012, 16, 12),
        new THREE.MeshBasicMaterial({ color: 0x50dec0, wireframe: true }));
    scene.add(contact);
    const measurement = new THREE.Mesh(new THREE.SphereGeometry(0.009, 16, 12),
        new THREE.MeshBasicMaterial({ color: 0xd496eb }));
    scene.add(measurement);

    function updateLine(line, points) {
        line.geometry.dispose();
        line.geometry = new THREE.BufferGeometry().setFromPoints(
            points.map(p => p.length === 3 ? new THREE.Vector3(...p) : new THREE.Vector3(p[0], 0, p[1])));
    }

    function update(state) {
        const items = state.scene_geometry;
        if (!items) return;
        const next = JSON.stringify(items.map(item => [item.type, item.size, item.color]));
        if (signature !== next) {
            for (const mesh of [...bodies.children]) {
                mesh.geometry.dispose();
                mesh.material.dispose();
                bodies.remove(mesh);
            }
            for (const item of items) {
                const [r, g, b, alpha] = item.color;
                const material = new THREE.MeshStandardMaterial({
                    color: new THREE.Color(r, g, b), roughness: 0.65,
                    transparent: alpha < 1, opacity: alpha, side: THREE.DoubleSide,
                });
                const mesh = new THREE.Mesh(shape(item), material);
                mesh.name = item.name;
                mesh.castShadow = item.type !== 'plane';
                mesh.receiveShadow = true;
                bodies.add(mesh);
            }
            signature = next;
        }
        items.forEach((item, index) => {
            const mesh = bodies.children[index];
            mesh.position.fromArray(item.position);
            const r = item.rotation;
            rotation.set(r[0], r[1], r[2], 0, r[3], r[4], r[5], 0,
                         r[6], r[7], r[8], 0, 0, 0, 0, 1);
            mesh.quaternion.setFromRotationMatrix(rotation);
        });
        updateLine(prediction, state.prediction_xyz || state.prediction);
        updateLine(trace, state.trace_xyz || state.trace);
        measurement.visible = Boolean(state.measurement);
        if (state.measurement_xyz) measurement.position.fromArray(state.measurement_xyz);
        else if (state.measurement) measurement.position.set(state.measurement[0], 0, state.measurement[1]);
        contact.visible = Boolean(state.plan);
        if (state.plan_xyz) contact.position.fromArray(state.plan_xyz.p);
        else if (state.plan) contact.position.set(state.plan.p[0], 0, state.plan.p[1]);
    }

    let width = 0;
    let height = 0;
    renderer.setAnimationLoop(() => {
        const nextWidth = container.clientWidth;
        const nextHeight = container.clientHeight;
        if (!nextWidth || !nextHeight) return;
        if (width !== nextWidth || height !== nextHeight) {
            width = nextWidth;
            height = nextHeight;
            renderer.setSize(width, height);
            camera.aspect = width / height;
            camera.updateProjectionMatrix();
        }
        controls.update();
        renderer.render(scene, camera);
    });
    renderer.domElement.addEventListener('webglcontextlost', event => {
        event.preventDefault();
        container.dispatchEvent(new CustomEvent('scene-error', {
            detail: '三维图形上下文已丢失，请刷新页面或切换二维视图。',
        }));
    });
    return { update, home };
}
