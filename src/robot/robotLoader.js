// robotLoader.js
import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { normalizeSpec, LOCAL_AXIS } from '../contract.js';

/**
 * 工具：收集模型内部所有节点名称，用于报错调试
 * @param {THREE.Object3D} root
 * @returns {string[]}
 */
function collectNames(root) {
  const out = [];
  root.traverse((o) => { if (o.name) out.push(o.name); });
  return out;
}

/**
 * 独立机器人加载器 robotLoader
 * @param {string} glbUrl glb模型路径
 * @param {object} jointMap joint_map.json解析后的对象
 * @returns {Promise<{robot:THREE.Object3D,joints:Array,tcp:THREE.Object3D}>}
 */
export async function robotLoader(glbUrl, jointMap) {
  // 常见误用：多传了 THREE、GLTFLoader 两个参数 —— 本文件自己已经 import，不需要再传。
  // 若 glbUrl 不是字符串，three 内部会抛出难以定位的 "url.lastIndexOf is not a function"。
  if (typeof glbUrl !== 'string') {
    throw new Error(
      '[robotLoader] 第一个参数必须是 GLB 路径字符串，实际收到 ' +
      Object.prototype.toString.call(glbUrl) + '。\n' +
      "          正确用法：robotLoader('./assets/robot_articulated.glb', jointMap)"
    );
  }

  const loader = new GLTFLoader();
  const gltf = await loader.loadAsync(glbUrl);
  const robot = gltf.scene;

  // 查找tcp末端节点
  const tcp = robot.getObjectByName('tcp', true);
  if (!tcp) {
    throw new Error(`[robotLoader] GLB找不到tcp节点。现有节点：${collectNames(robot).join(', ')}`);
  }

  // 解析joint_map，兼容新旧格式
  const specs = normalizeSpec(jointMap);
  const joints = [];
  const missingNode = [];

  for (const js of specs) {
    const nodeName = js.node || js.name;
    const node = robot.getObjectByName(nodeName, true);
    if (!node) {
      missingNode.push(nodeName);
      continue;
    }
    // 角度限位 deg -> rad
    const lower = THREE.MathUtils.degToRad(Number(js.limit?.lower ?? -180));
    const upper = THREE.MathUtils.degToRad(Number(js.limit?.upper ?? 180));
    if (!Number.isFinite(lower) || !Number.isFinite(upper) || !(lower < upper)) {
      throw new Error(
        `[robotLoader] 关节 ${js.name} 的限位非法：` +
        `lower=${js.limit?.lower} upper=${js.limit?.upper}`
      );
    }

    joints.push({
      name: js.name,
      node,
      axis: LOCAL_AXIS.clone(),
      lower,
      upper,
      angle: 0,
      qZero: node.quaternion.clone(), // 保存模型原始静止姿态
      spec: js
    });
  }

  // -------- 核心校验：确认5个关节全部识别 --------
  if (missingNode.length > 0) {
    throw new Error(`[robotLoader] 缺失骨骼节点：${missingNode.join(', ')}`);
  }
  if (joints.length !== 5) {
    throw new Error(`[robotLoader] 关节数量校验失败！期望=5，实际读到=${joints.length}`);
  }

  // 打印识别到的关节名字，控制台看J1‑J5是否齐全
  console.log('[robotLoader] ✅识别成功，关节列表：', joints.map(j=>j.name));

  return { robot, joints, tcp };
}
