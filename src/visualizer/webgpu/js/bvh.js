// Binned-SAH BLAS, SAH TLAS, emissive triangle light CDF, and moving-box
// builder for TinyPathTracer WebGPU. Matches shaders/common.wgsl layouts 1:1.

const INF = 1e30;
const SAH_BINS = 12;

export function quatRotate(q, x, y, z) {
  // q = [qx, qy, qz, qw]
  const qx = q[0], qy = q[1], qz = q[2], qw = q[3];
  const tx = 2 * (qy * z - qz * y);
  const ty = 2 * (qz * x - qx * z);
  const tz = 2 * (qx * y - qy * x);
  return [
    x + qw * tx + (qy * tz - qz * ty),
    y + qw * ty + (qz * tx - qx * tz),
    z + qw * tz + (qx * ty - qy * tx),
  ];
}

export function transformPoint(pos, orn, scale, lx, ly, lz) {
  const r = quatRotate(orn, lx * scale[0], ly * scale[1], lz * scale[2]);
  return [r[0] + pos[0], r[1] + pos[1], r[2] + pos[2]];
}

export function transformBox(pos, orn, scale, bminX, bminY, bminZ, bmaxX, bmaxY, bmaxZ, out, off) {
  let mx0 = INF, my0 = INF, mz0 = INF;
  let mx1 = -INF, my1 = -INF, mz1 = -INF;
  const xs = [bminX, bmaxX];
  const ys = [bminY, bmaxY];
  const zs = [bminZ, bmaxZ];
  for (let ix = 0; ix < 2; ix++) {
    for (let iy = 0; iy < 2; iy++) {
      for (let iz = 0; iz < 2; iz++) {
        const p = transformPoint(pos, orn, scale, xs[ix], ys[iy], zs[iz]);
        if (p[0] < mx0) mx0 = p[0];
        if (p[1] < my0) my0 = p[1];
        if (p[2] < mz0) mz0 = p[2];
        if (p[0] > mx1) mx1 = p[0];
        if (p[1] > my1) my1 = p[1];
        if (p[2] > mz1) mz1 = p[2];
      }
    }
  }
  out[off + 0] = mx0; out[off + 1] = my0; out[off + 2] = mz0;
  out[off + 3] = mx1; out[off + 4] = my1; out[off + 5] = mz1;
}

function surfaceArea(x0, y0, z0, x1, y1, z1) {
  const dx = Math.max(0, x1 - x0);
  const dy = Math.max(0, y1 - y0);
  const dz = Math.max(0, z1 - z0);
  return dx * dy + dy * dz + dz * dx;
}

/**
 * Builds a binned-SAH binary BVH over `numTris` triangles starting at `triOffset`.
 * Writes into `blasBox` (Float32Array, 6 floats/node) and `blasNodeU32` / `blasNodeF32`
 * (views on the same ArrayBuffer, 16 words/node) starting at `nodeOffset`.
 *
 * Layout required by common.wgsl:
 *   Internal nodes: [nodeOffset .. nodeOffset + numTris - 2]
 *   Leaf nodes:     [nodeOffset + numTris - 1 .. nodeOffset + 2*numTris - 2]
 */
export function buildBLAS(vertices, triVertices, triOffset, numTris, nodeOffset, blasBox, blasNodeF32, blasNodeI32) {
  if (numTris <= 0) return;

  const prims = new Int32Array(numTris);
  const triBox = new Float32Array(numTris * 6);
  const triCent = new Float32Array(numTris * 3);

  for (let i = 0; i < numTris; i++) {
    const gTri = triOffset + i;
    prims[i] = gTri;
    const i0 = triVertices[gTri * 3 + 0] * 9;
    const i1 = triVertices[gTri * 3 + 1] * 9;
    const i2 = triVertices[gTri * 3 + 2] * 9;
    const ax = vertices[i0], ay = vertices[i0 + 1], az = vertices[i0 + 2];
    const bx = vertices[i1], by = vertices[i1 + 1], bz = vertices[i1 + 2];
    const cx = vertices[i2], cy = vertices[i2 + 1], cz = vertices[i2 + 2];
    const x0 = Math.min(ax, bx, cx), y0 = Math.min(ay, by, cy), z0 = Math.min(az, bz, cz);
    const x1 = Math.max(ax, bx, cx), y1 = Math.max(ay, by, cy), z1 = Math.max(az, bz, cz);
    const bo = i * 6;
    triBox[bo + 0] = x0; triBox[bo + 1] = y0; triBox[bo + 2] = z0;
    triBox[bo + 3] = x1; triBox[bo + 4] = y1; triBox[bo + 5] = z1;
    const co = i * 3;
    triCent[co + 0] = 0.5 * (x0 + x1);
    triCent[co + 1] = 0.5 * (y0 + y1);
    triCent[co + 2] = 0.5 * (z0 + z1);
  }

  let nextInternal = nodeOffset;
  let nextLeaf = nodeOffset + numTris - 1;

  // Scratch arrays for SAH binning
  const binCount = new Int32Array(SAH_BINS);
  const binMinX = new Float32Array(SAH_BINS);
  const binMinY = new Float32Array(SAH_BINS);
  const binMinZ = new Float32Array(SAH_BINS);
  const binMaxX = new Float32Array(SAH_BINS);
  const binMaxY = new Float32Array(SAH_BINS);
  const binMaxZ = new Float32Array(SAH_BINS);
  const rightArea = new Float32Array(SAH_BINS);
  const rightCount = new Int32Array(SAH_BINS);

  const localIdx = new Int32Array(numTris);
  for (let i = 0; i < numTris; i++) localIdx[i] = i;

  function buildRange(start, end) {
    const count = end - start;
    if (count === 1) {
      const leaf = nextLeaf++;
      const li = localIdx[start];
      const gTri = prims[li];
      const bo = li * 6;
      const dstB = leaf * 6;
      blasBox[dstB + 0] = triBox[bo + 0]; blasBox[dstB + 1] = triBox[bo + 1]; blasBox[dstB + 2] = triBox[bo + 2];
      blasBox[dstB + 3] = triBox[bo + 3]; blasBox[dstB + 4] = triBox[bo + 4]; blasBox[dstB + 5] = triBox[bo + 5];

      const i0 = triVertices[gTri * 3 + 0] * 9;
      const i1 = triVertices[gTri * 3 + 1] * 9;
      const i2 = triVertices[gTri * 3 + 2] * 9;
      const ax = vertices[i0], ay = vertices[i0 + 1], az = vertices[i0 + 2];
      const e1x = vertices[i1] - ax, e1y = vertices[i1 + 1] - ay, e1z = vertices[i1 + 2] - az;
      const e2x = vertices[i2] - ax, e2y = vertices[i2 + 1] - ay, e2z = vertices[i2 + 2] - az;

      const pn = leaf * 16;
      blasNodeF32[pn + 0] = ax;  blasNodeF32[pn + 1] = ay;  blasNodeF32[pn + 2] = az;
      blasNodeF32[pn + 3] = e1x; blasNodeF32[pn + 4] = e1y; blasNodeF32[pn + 5] = e1z;
      blasNodeF32[pn + 6] = e2x; blasNodeF32[pn + 7] = e2y; blasNodeF32[pn + 8] = e2z;
      blasNodeI32[pn + 9] = gTri;
      return leaf;
    }

    const node = nextInternal++;
    // Compute node AABB & centroid bounds
    let bx0 = INF, by0 = INF, bz0 = INF, bx1 = -INF, by1 = -INF, bz1 = -INF;
    let cx0 = INF, cy0 = INF, cz0 = INF, cx1 = -INF, cy1 = -INF, cz1 = -INF;
    for (let i = start; i < end; i++) {
      const li = localIdx[i];
      const bo = li * 6;
      if (triBox[bo + 0] < bx0) bx0 = triBox[bo + 0];
      if (triBox[bo + 1] < by0) by0 = triBox[bo + 1];
      if (triBox[bo + 2] < bz0) bz0 = triBox[bo + 2];
      if (triBox[bo + 3] > bx1) bx1 = triBox[bo + 3];
      if (triBox[bo + 4] > by1) by1 = triBox[bo + 4];
      if (triBox[bo + 5] > bz1) bz1 = triBox[bo + 5];
      const co = li * 3;
      const cx = triCent[co], cy = triCent[co + 1], cz = triCent[co + 2];
      if (cx < cx0) cx0 = cx; if (cx > cx1) cx1 = cx;
      if (cy < cy0) cy0 = cy; if (cy > cy1) cy1 = cy;
      if (cz < cz0) cz0 = cz; if (cz > cz1) cz1 = cz;
    }

    const dstB = node * 6;
    blasBox[dstB + 0] = bx0; blasBox[dstB + 1] = by0; blasBox[dstB + 2] = bz0;
    blasBox[dstB + 3] = bx1; blasBox[dstB + 4] = by1; blasBox[dstB + 5] = bz1;

    let mid = (start + end) >> 1;
    if (count > 2) {
      const ext = [cx1 - cx0, cy1 - cy0, cz1 - cz0];
      const cmin = [cx0, cy0, cz0];
      let bestCost = INF;
      let bestAxis = -1;
      let bestSplit = 0;

      for (let axis = 0; axis < 3; axis++) {
        if (ext[axis] < 1e-7) continue;
        binCount.fill(0);
        binMinX.fill(INF); binMinY.fill(INF); binMinZ.fill(INF);
        binMaxX.fill(-INF); binMaxY.fill(-INF); binMaxZ.fill(-INF);
        const scale = SAH_BINS / ext[axis];
        const origin = cmin[axis];

        for (let i = start; i < end; i++) {
          const li = localIdx[i];
          let b = ((triCent[li * 3 + axis] - origin) * scale) | 0;
          if (b >= SAH_BINS) b = SAH_BINS - 1;
          else if (b < 0) b = 0;
          binCount[b]++;
          const bo = li * 6;
          if (triBox[bo + 0] < binMinX[b]) binMinX[b] = triBox[bo + 0];
          if (triBox[bo + 1] < binMinY[b]) binMinY[b] = triBox[bo + 1];
          if (triBox[bo + 2] < binMinZ[b]) binMinZ[b] = triBox[bo + 2];
          if (triBox[bo + 3] > binMaxX[b]) binMaxX[b] = triBox[bo + 3];
          if (triBox[bo + 4] > binMaxY[b]) binMaxY[b] = triBox[bo + 4];
          if (triBox[bo + 5] > binMaxZ[b]) binMaxZ[b] = triBox[bo + 5];
        }

        // Right sweep
        let rx0 = INF, ry0 = INF, rz0 = INF, rx1 = -INF, ry1 = -INF, rz1 = -INF;
        let rc = 0;
        for (let b = SAH_BINS - 1; b >= 1; b--) {
          if (binCount[b] > 0) {
            if (binMinX[b] < rx0) rx0 = binMinX[b];
            if (binMinY[b] < ry0) ry0 = binMinY[b];
            if (binMinZ[b] < rz0) rz0 = binMinZ[b];
            if (binMaxX[b] > rx1) rx1 = binMaxX[b];
            if (binMaxY[b] > ry1) ry1 = binMaxY[b];
            if (binMaxZ[b] > rz1) rz1 = binMaxZ[b];
            rc += binCount[b];
          }
          rightArea[b] = rc > 0 ? surfaceArea(rx0, ry0, rz0, rx1, ry1, rz1) : 0;
          rightCount[b] = rc;
        }

        // Left sweep
        let lx0 = INF, ly0 = INF, lz0 = INF, lx1 = -INF, ly1 = -INF, lz1 = -INF;
        let lc = 0;
        for (let b = 0; b < SAH_BINS - 1; b++) {
          if (binCount[b] > 0) {
            if (binMinX[b] < lx0) lx0 = binMinX[b];
            if (binMinY[b] < ly0) ly0 = binMinY[b];
            if (binMinZ[b] < lz0) lz0 = binMinZ[b];
            if (binMaxX[b] > lx1) lx1 = binMaxX[b];
            if (binMaxY[b] > ly1) ly1 = binMaxY[b];
            if (binMaxZ[b] > lz1) lz1 = binMaxZ[b];
            lc += binCount[b];
          }
          const rcNext = rightCount[b + 1];
          if (lc > 0 && rcNext > 0) {
            const cost = lc * surfaceArea(lx0, ly0, lz0, lx1, ly1, lz1) + rcNext * rightArea[b + 1];
            if (cost < bestCost) {
              bestCost = cost;
              bestAxis = axis;
              bestSplit = origin + (b + 1) * (ext[axis] / SAH_BINS);
            }
          }
        }
      }

      if (bestAxis >= 0) {
        let l = start, r = end - 1;
        while (l <= r) {
          if (triCent[localIdx[l] * 3 + bestAxis] < bestSplit) {
            l++;
          } else {
            const tmp = localIdx[l];
            localIdx[l] = localIdx[r];
            localIdx[r] = tmp;
            r--;
          }
        }
        if (l > start && l < end) mid = l;
      }
    }

    const c0 = buildRange(start, mid);
    const c1 = buildRange(mid, end);

    const pn = node * 16;
    const b0 = c0 * 6, b1 = c1 * 6;
    blasNodeF32[pn + 0] = blasBox[b0 + 0]; blasNodeF32[pn + 1] = blasBox[b0 + 1]; blasNodeF32[pn + 2] = blasBox[b0 + 2];
    blasNodeF32[pn + 3] = blasBox[b0 + 3]; blasNodeF32[pn + 4] = blasBox[b0 + 4]; blasNodeF32[pn + 5] = blasBox[b0 + 5];
    blasNodeF32[pn + 6] = blasBox[b1 + 0]; blasNodeF32[pn + 7] = blasBox[b1 + 1]; blasNodeF32[pn + 8] = blasBox[b1 + 2];
    blasNodeF32[pn + 9] = blasBox[b1 + 3]; blasNodeF32[pn + 10] = blasBox[b1 + 4]; blasNodeF32[pn + 11] = blasBox[b1 + 5];
    blasNodeI32[pn + 12] = c0;
    blasNodeI32[pn + 13] = c1;
    return node;
  }

  buildRange(0, numTris);
}

/**
 * Builds a SAH TLAS over all active instances.
 * Returns { leaves, tlasChild (Int32Array), tlasBox (Float32Array), tlasPrim (Int32Array), worldBox }.
 */
export function buildTLAS(instances, shapes, blasBox) {
  const active = [];
  for (let i = 0; i < instances.length; i++) {
    const inst = instances[i];
    if (inst.shape < 0 || inst.shape >= shapes.length) continue;
    const sh = shapes[inst.shape];
    if (sh.kind === 0 && sh.numTris <= 0) continue;
    active.push(i);
  }
  const n = active.length;
  if (n === 0) {
    return {
      leaves: 0,
      tlasChild: new Int32Array(2),
      tlasBox: new Float32Array(6),
      tlasPrim: new Int32Array(1),
      worldBox: [0, 0, 0, 0, 0, 0],
    };
  }

  const instBox = new Float32Array(n * 6);
  const instCent = new Float32Array(n * 3);
  for (let k = 0; k < n; k++) {
    const idx = active[k];
    const inst = instances[idx];
    const sh = shapes[inst.shape];
    let lx0, ly0, lz0, lx1, ly1, lz1;
    if (sh.kind === 1) {
      // Unit sphere of radius 0.5
      lx0 = -0.5; ly0 = -0.5; lz0 = -0.5;
      lx1 = 0.5;  ly1 = 0.5;  lz1 = 0.5;
    } else {
      const rb = sh.nodeOffset * 6;
      lx0 = blasBox[rb + 0]; ly0 = blasBox[rb + 1]; lz0 = blasBox[rb + 2];
      lx1 = blasBox[rb + 3]; ly1 = blasBox[rb + 4]; lz1 = blasBox[rb + 5];
    }
    transformBox(inst.pos, inst.orn, inst.scale, lx0, ly0, lz0, lx1, ly1, lz1, instBox, k * 6);
    instCent[k * 3 + 0] = 0.5 * (instBox[k * 6 + 0] + instBox[k * 6 + 3]);
    instCent[k * 3 + 1] = 0.5 * (instBox[k * 6 + 1] + instBox[k * 6 + 4]);
    instCent[k * 3 + 2] = 0.5 * (instBox[k * 6 + 2] + instBox[k * 6 + 5]);
  }

  const numNodes = 2 * n - 1;
  const tlasChild = new Int32Array(Math.max(2 * Math.max(n - 1, 1), 2));
  const tlasBox = new Float32Array(numNodes * 6);
  const tlasPrim = new Int32Array(numNodes);
  const order = new Int32Array(n);
  for (let k = 0; k < n; k++) order[k] = k;

  let nextInternal = 0;
  let nextLeaf = n - 1;

  function buildRange(start, end) {
    const count = end - start;
    if (count === 1) {
      const leaf = nextLeaf++;
      const k = order[start];
      tlasPrim[leaf] = active[k];
      for (let d = 0; d < 6; d++) tlasBox[leaf * 6 + d] = instBox[k * 6 + d];
      return leaf;
    }
    const node = nextInternal++;
    let bx0 = INF, by0 = INF, bz0 = INF, bx1 = -INF, by1 = -INF, bz1 = -INF;
    let cx0 = INF, cy0 = INF, cz0 = INF, cx1 = -INF, cy1 = -INF, cz1 = -INF;
    for (let i = start; i < end; i++) {
      const k = order[i];
      const bo = k * 6;
      if (instBox[bo + 0] < bx0) bx0 = instBox[bo + 0];
      if (instBox[bo + 1] < by0) by0 = instBox[bo + 1];
      if (instBox[bo + 2] < bz0) bz0 = instBox[bo + 2];
      if (instBox[bo + 3] > bx1) bx1 = instBox[bo + 3];
      if (instBox[bo + 4] > by1) by1 = instBox[bo + 4];
      if (instBox[bo + 5] > bz1) bz1 = instBox[bo + 5];
      const cx = instCent[k * 3], cy = instCent[k * 3 + 1], cz = instCent[k * 3 + 2];
      if (cx < cx0) cx0 = cx; if (cx > cx1) cx1 = cx;
      if (cy < cy0) cy0 = cy; if (cy > cy1) cy1 = cy;
      if (cz < cz0) cz0 = cz; if (cz > cz1) cz1 = cz;
    }
    tlasBox[node * 6 + 0] = bx0; tlasBox[node * 6 + 1] = by0; tlasBox[node * 6 + 2] = bz0;
    tlasBox[node * 6 + 3] = bx1; tlasBox[node * 6 + 4] = by1; tlasBox[node * 6 + 5] = bz1;

    const ex = cx1 - cx0, ey = cy1 - cy0, ez = cz1 - cz0;
    const axis = ex >= ey && ex >= ez ? 0 : (ey >= ez ? 1 : 2);
    const pivot = axis === 0 ? 0.5 * (cx0 + cx1) : (axis === 1 ? 0.5 * (cy0 + cy1) : 0.5 * (cz0 + cz1));
    let l = start, r = end - 1;
    while (l <= r) {
      if (instCent[order[l] * 3 + axis] < pivot) {
        l++;
      } else {
        const tmp = order[l];
        order[l] = order[r];
        order[r] = tmp;
        r--;
      }
    }
    let mid = (l > start && l < end) ? l : ((start + end) >> 1);
    const c0 = buildRange(start, mid);
    const c1 = buildRange(mid, end);
    tlasChild[node * 2 + 0] = c0;
    tlasChild[node * 2 + 1] = c1;
    return node;
  }

  buildRange(0, n);
  return {
    leaves: n,
    tlasChild,
    tlasBox,
    tlasPrim,
    worldBox: [tlasBox[0], tlasBox[1], tlasBox[2], tlasBox[3], tlasBox[4], tlasBox[5]],
  };
}

/**
 * Builds world-space emissive triangle light table (16 floats/tri) + CDF.
 */
export function buildTriLights(instances, shapes, vertices, triVertices) {
  let totalTris = 0;
  for (let i = 0; i < instances.length; i++) {
    const inst = instances[i];
    if (inst.shape < 0 || inst.shape >= shapes.length) continue;
    const sh = shapes[inst.shape];
    if (sh.kind === 0 && sh.material === 3 && sh.numTris > 0) {
      const lum = 0.2126 * sh.emission[0] + 0.7152 * sh.emission[1] + 0.0722 * sh.emission[2];
      if (lum > 0) totalTris += sh.numTris;
    }
  }
  if (totalTris === 0) {
    return { count: 0, triLights: new Float32Array(16), triLightCdf: new Float32Array(1) };
  }
  const triLights = new Float32Array(totalTris * 16);
  const triLightCdf = new Float32Array(totalTris);
  let k = 0;
  let running = 0;
  for (let i = 0; i < instances.length; i++) {
    const inst = instances[i];
    if (inst.shape < 0 || inst.shape >= shapes.length) continue;
    const sh = shapes[inst.shape];
    if (sh.kind !== 0 || sh.material !== 3 || sh.numTris <= 0) continue;
    const lum = 0.2126 * sh.emission[0] + 0.7152 * sh.emission[1] + 0.0722 * sh.emission[2];
    if (lum <= 0) continue;
    for (let t = 0; t < sh.numTris; t++) {
      const gTri = sh.triOffset + t;
      const i0 = triVertices[gTri * 3 + 0] * 9;
      const i1 = triVertices[gTri * 3 + 1] * 9;
      const i2 = triVertices[gTri * 3 + 2] * 9;
      const p0 = transformPoint(inst.pos, inst.orn, inst.scale, vertices[i0], vertices[i0 + 1], vertices[i0 + 2]);
      const p1 = transformPoint(inst.pos, inst.orn, inst.scale, vertices[i1], vertices[i1 + 1], vertices[i1 + 2]);
      const p2 = transformPoint(inst.pos, inst.orn, inst.scale, vertices[i2], vertices[i2 + 1], vertices[i2 + 2]);
      const e1x = p1[0] - p0[0], e1y = p1[1] - p0[1], e1z = p1[2] - p0[2];
      const e2x = p2[0] - p0[0], e2y = p2[1] - p0[1], e2z = p2[2] - p0[2];
      const cx = e1y * e2z - e1z * e2y;
      const cy = e1z * e2x - e1x * e2z;
      const cz = e1x * e2y - e1y * e2x;
      const area = 0.5 * Math.sqrt(cx * cx + cy * cy + cz * cz);
      const power = area * lum;
      const o = k * 16;
      triLights[o + 0] = p0[0]; triLights[o + 1] = p0[1]; triLights[o + 2] = p0[2];
      triLights[o + 3] = e1x;   triLights[o + 4] = e1y;   triLights[o + 5] = e1z;
      triLights[o + 6] = e2x;   triLights[o + 7] = e2y;   triLights[o + 8] = e2z;
      triLights[o + 9] = sh.emission[0]; triLights[o + 10] = sh.emission[1]; triLights[o + 11] = sh.emission[2];
      triLights[o + 12] = area;
      triLights[o + 13] = power;
      triLights[o + 14] = 0;
      triLights[o + 15] = sh.singleSidedEmission ? 1.0 : 0.0;
      running += power;
      triLightCdf[k] = running;
      k++;
    }
  }
  return { count: totalTris, triLights, triLightCdf };
}

/**
 * Finds moving instances between prevInstances and instances and writes expanded AABBs
 * (13 floats/box: cur[6], prev[6], instId) for SVGF temporal shadow ghost suppression.
 */
export function buildMovingBoxes(instances, prevInstances, shapes, blasBox, maxBoxes = 1024) {
  const out = new Float32Array(Math.max(maxBoxes, 1) * 13);
  const tmpCur = new Float32Array(6);
  const tmpPrev = new Float32Array(6);
  let count = 0;
  for (let i = 0; i < instances.length && count < maxBoxes; i++) {
    const c = instances[i];
    const p = prevInstances[i];
    if (!p || c.shape < 0) continue;
    let diff = 0;
    for (let d = 0; d < 3; d++) {
      diff = Math.max(diff, Math.abs(c.pos[d] - p.pos[d]), Math.abs(c.scale[d] - p.scale[d]));
    }
    for (let d = 0; d < 4; d++) diff = Math.max(diff, Math.abs(c.orn[d] - p.orn[d]));
    if (diff < 1e-6) continue;
    const sh = shapes[c.shape];
    let lx0 = -0.5, ly0 = -0.5, lz0 = -0.5, lx1 = 0.5, ly1 = 0.5, lz1 = 0.5;
    if (sh.kind === 0 && sh.numTris > 0) {
      const rb = sh.nodeOffset * 6;
      lx0 = blasBox[rb]; ly0 = blasBox[rb + 1]; lz0 = blasBox[rb + 2];
      lx1 = blasBox[rb + 3]; ly1 = blasBox[rb + 4]; lz1 = blasBox[rb + 5];
    }
    transformBox(c.pos, c.orn, c.scale, lx0, ly0, lz0, lx1, ly1, lz1, tmpCur, 0);
    transformBox(p.pos, p.orn, p.scale, lx0, ly0, lz0, lx1, ly1, lz1, tmpPrev, 0);
    const pad = 0.25 * Math.max(
      tmpCur[3] - tmpCur[0], tmpCur[4] - tmpCur[1], tmpCur[5] - tmpCur[2], 0.5
    );
    const o = count * 13;
    out[o + 0] = tmpCur[0] - pad;  out[o + 1] = tmpCur[1] - pad;  out[o + 2] = tmpCur[2] - pad;
    out[o + 3] = tmpCur[3] + pad;  out[o + 4] = tmpCur[4] + pad;  out[o + 5] = tmpCur[5] + pad;
    out[o + 6] = tmpPrev[0] - pad; out[o + 7] = tmpPrev[1] - pad; out[o + 8] = tmpPrev[2] - pad;
    out[o + 9] = tmpPrev[3] + pad; out[o + 10] = tmpPrev[4] + pad; out[o + 11] = tmpPrev[5] + pad;
    out[o + 12] = i;
    count++;
  }
  return { count, boxes: out };
}
