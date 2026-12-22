export type Files = Map<string, Uint8Array>;

export async function unpackAssets(pack: ArrayBuffer): Promise<Files> {
  const stream = new Blob([pack]).stream().pipeThrough(new DecompressionStream('gzip'));
  const bytes = new Uint8Array(await new Response(stream).arrayBuffer());
  const headerLength = new DataView(bytes.buffer).getUint32(0, true);
  const index: [string, number][] = JSON.parse(new TextDecoder().decode(bytes.subarray(4, 4 + headerLength)));
  const files: Files = new Map();
  let offset = 4 + headerLength;
  for (const [name, length] of index) {
    files.set(name, bytes.subarray(offset, offset + length));
    offset += length;
  }
  return files;
}

export async function download(url: string, size: number, onProgress: (fraction: number) => void): Promise<ArrayBuffer> {
  const response = await fetch(url);
  if (!response.ok || !response.body) throw new Error(`${url}: HTTP ${response.status}`);
  const reader = response.body.getReader();
  const chunks: Uint8Array[] = [];
  let received = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    chunks.push(value);
    received += value.length;
    if (size) onProgress(Math.min(1, received / size));
  }
  onProgress(1);
  const result = new Uint8Array(received);
  let offset = 0;
  for (const chunk of chunks) {
    result.set(chunk, offset);
    offset += chunk.length;
  }
  return result.buffer;
}
