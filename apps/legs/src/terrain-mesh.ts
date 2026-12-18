import * as THREE from 'three';
import {
  sampleTerrainStream,
  TERRAIN_STREAM_CONFIG,
  type TerrainChunk,
  type TerrainConfig,
  type TerrainStreamState,
} from '@datum/gait';
import type { ThemeTokens } from '@datum/scene';

function disposeGroup(group: THREE.Group): void {
  group.traverse((obj) => {
    if ((obj as THREE.Mesh).geometry) {
      (obj as THREE.Mesh).geometry.dispose();
    }
  });
}

function buildChunkMesh(
  chunk: TerrainChunk,
  stream: TerrainStreamState,
  mat: THREE.MeshStandardMaterial,
  edgeMat: THREE.LineBasicMaterial,
  iceMat: THREE.MeshStandardMaterial,
): THREE.Group {
  const group = new THREE.Group();
  const len = chunk.endX - chunk.startX;
  const width = TERRAIN_STREAM_CONFIG.chunkWidthM;

  if (chunk.kind === 'flat') return group;

  if (chunk.kind === 'low_friction') {
    const patchLen = Math.max(0.5, len - 0.8);
    const patch = new THREE.Mesh(new THREE.PlaneGeometry(patchLen, 1.3), iceMat);
    patch.rotation.x = -Math.PI / 2;
    patch.position.set(chunk.startX + len * 0.5, 0.002, 0);
    group.add(patch);
    return group;
  }

  if (chunk.kind === 'stairs') {
    const run = Math.max(0.12, stream.config.stairRun);
    const rise = stream.config.stairRise;
    const nSteps = TERRAIN_STREAM_CONFIG.stairsStepCount;
    const stairLen = nSteps * run;
    const isUp = chunk.index % 2 === 0;

    for (let i = 1; i <= nSteps; i++) {
      const h = isUp ? i * rise : Math.max(0.005, chunk.baseZ - i * rise);
      if (h <= 0.002) continue;
      const geo = new THREE.BoxGeometry(run, h, width);
      const mesh = new THREE.Mesh(geo, mat);
      mesh.position.set(chunk.startX + (i - 0.5) * run, h * 0.5, 0);
      mesh.receiveShadow = true;
      mesh.castShadow = true;
      mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo), edgeMat));
      group.add(mesh);
    }

    // Flat top landing (on ascending chunk) after stairs end so robot never walks in air
    const landingLen = len - stairLen;
    if (isUp && landingLen > 0.02 && chunk.endZ > 0.002) {
      const geo = new THREE.BoxGeometry(landingLen, chunk.endZ, width);
      const mesh = new THREE.Mesh(geo, mat);
      mesh.position.set(chunk.startX + stairLen + landingLen * 0.5, chunk.endZ * 0.5, 0);
      mesh.receiveShadow = true;
      mesh.castShadow = true;
      mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo), edgeMat));
      group.add(mesh);
    }
    return group;
  }

  if (chunk.kind === 'blocks') {
    for (const b of chunk.blocks) {
      const geo = new THREE.BoxGeometry(b.sx, b.height, b.sy);
      const mesh = new THREE.Mesh(geo, mat);
      mesh.position.set(b.cx, b.height * 0.5, -b.cy);
      mesh.receiveShadow = true;
      mesh.castShadow = true;
      mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(geo), edgeMat));
      group.add(mesh);
    }
    return group;
  }

  if (chunk.kind === 'slope') {
    const segX = 24;
    const geo = new THREE.PlaneGeometry(len, width, segX, 2);
    geo.rotateX(-Math.PI / 2);
    const pos = geo.attributes['position'] as THREE.BufferAttribute;
    for (let i = 0; i < pos.count; i++) {
      const x = pos.getX(i) + chunk.startX + len * 0.5;
      const z = pos.getZ(i);
      pos.setX(i, x);
      pos.setY(i, sampleTerrainStream(x, -z, stream).height);
    }
    geo.computeVertexNormals();
    const mesh = new THREE.Mesh(geo, mat);
    mesh.receiveShadow = true;
    group.add(mesh);
    return group;
  }

  // 'rocks': heightfield grid mesh matching sampleTerrainStream
  const segX = 32;
  const segZ = 18;
  const geo = new THREE.PlaneGeometry(len, width, segX, segZ);
  geo.rotateX(-Math.PI / 2);
  const pos = geo.attributes['position'] as THREE.BufferAttribute;
  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i) + chunk.startX + len * 0.5;
    const z = pos.getZ(i);
    pos.setX(i, x);
    pos.setY(i, sampleTerrainStream(x, -z, stream).height);
  }
  geo.computeVertexNormals();
  const mesh = new THREE.Mesh(geo, mat);
  mesh.receiveShadow = true;
  group.add(mesh);
  return group;
}

export class TerrainMeshManager {
  readonly group = new THREE.Group();
  private chunkMeshes = new Map<number, THREE.Group>();
  private mat: THREE.MeshStandardMaterial;
  private edgeMat: THREE.LineBasicMaterial;
  private iceMat: THREE.MeshStandardMaterial;

  constructor(tokens: ThemeTokens) {
    this.mat = new THREE.MeshStandardMaterial({
      color: tokens.panel,
      roughness: 0.9,
      metalness: 0.04,
    });
    this.edgeMat = new THREE.LineBasicMaterial({
      color: tokens.outline,
      transparent: true,
      opacity: 0.35,
    });
    this.iceMat = new THREE.MeshStandardMaterial({
      color: tokens.amber,
      transparent: true,
      opacity: 0.25,
      roughness: 0.2,
    });
  }

  setTheme(tokens: ThemeTokens): void {
    this.mat.color.setHex(tokens.panel);
    this.edgeMat.color.setHex(tokens.outline);
    this.iceMat.color.setHex(tokens.amber);
  }

  clear(): void {
    for (const g of this.chunkMeshes.values()) {
      this.group.remove(g);
      disposeGroup(g);
    }
    this.chunkMeshes.clear();
  }

  sync(stream: TerrainStreamState): void {
    for (const [idx, g] of this.chunkMeshes) {
      if (!stream.chunks.has(idx)) {
        this.group.remove(g);
        disposeGroup(g);
        this.chunkMeshes.delete(idx);
      }
    }
    for (const [idx, chunk] of stream.chunks) {
      if (!this.chunkMeshes.has(idx)) {
        const meshGroup = buildChunkMesh(chunk, stream, this.mat, this.edgeMat, this.iceMat);
        this.chunkMeshes.set(idx, meshGroup);
        this.group.add(meshGroup);
      }
    }
  }
}

export function buildTerrainMeshGroup(config: TerrainConfig, tokens: ThemeTokens): THREE.Group {
  const mgr = new TerrainMeshManager(tokens);
  if (config.stream) mgr.sync(config.stream);
  return mgr.group;
}
