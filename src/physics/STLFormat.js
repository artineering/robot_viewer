/**
 * MuJoCo reads only binary STL files. Many robot descriptions (and
 * robotBuilder's examples) ship text ("solid ...") STL files, so those are
 * rewritten as binary before MuJoCo sees them.
 */

/** Whether an STL file is the text kind. */
export function isTextSTL(buffer) {
    const bytes = new Uint8Array(buffer);
    if (bytes.length >= 84) {
        // A binary file's size is fixed by its triangle count.
        const count = new DataView(buffer instanceof ArrayBuffer ? buffer : bytes.buffer, bytes.byteOffset).getUint32(80, true);
        if (84 + count * 50 === bytes.length) return false;
    }
    const head = new TextDecoder().decode(bytes.subarray(0, Math.min(bytes.length, 1024))).trimStart();
    return head.startsWith('solid') && /facet|endsolid/.test(head + new TextDecoder().decode(bytes.subarray(Math.max(0, bytes.length - 64))));
}

/**
 * Returns the STL as binary bytes, converting a text STL if needed.
 * @param {ArrayBuffer} buffer
 * @returns {Uint8Array}
 */
export function toBinarySTL(buffer) {
    if (!isTextSTL(buffer)) return new Uint8Array(buffer);
    const text = new TextDecoder().decode(new Uint8Array(buffer));
    const vertices = [];
    const pattern = /vertex\s+(\S+)\s+(\S+)\s+(\S+)/g;
    let match;
    while ((match = pattern.exec(text)) !== null) {
        vertices.push(Number(match[1]), Number(match[2]), Number(match[3]));
    }
    const triangles = Math.floor(vertices.length / 9);
    const out = new ArrayBuffer(84 + triangles * 50);
    const view = new DataView(out);
    view.setUint32(80, triangles, true);
    for (let t = 0; t < triangles; t++) {
        const base = 84 + t * 50;
        const v = vertices.slice(t * 9, t * 9 + 9);
        // Normal from the vertices (the file's normal may be missing or stale)
        const ax = v[3] - v[0], ay = v[4] - v[1], az = v[5] - v[2];
        const bx = v[6] - v[0], by = v[7] - v[1], bz = v[8] - v[2];
        let nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
        const n = Math.hypot(nx, ny, nz) || 1;
        nx /= n; ny /= n; nz /= n;
        [nx, ny, nz, ...v].forEach((value, i) => view.setFloat32(base + i * 4, value, true));
    }
    return new Uint8Array(out);
}
