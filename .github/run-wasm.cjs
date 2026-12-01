const { readFileSync } = require("node:fs");

const moduleBytes = readFileSync(process.argv[2]);
const wasm = new WebAssembly.Instance(new WebAssembly.Module(moduleBytes));
process.exitCode = wasm.exports.main(0, 0);
if (process.exitCode === 0) {
  console.log("WebAssembly state and event corpus matched");
}
