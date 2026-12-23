// Writes CODE_MAP.md: one line per source file, taken from the comment above its first class or function.
// Run from the repository root:  node tools/code-map.mjs
import { readdirSync, readFileSync, writeFileSync, statSync } from "node:fs";
import { join } from "node:path";

const APP = "app/src/main/java/io/github/invinciblexray/andropi";
const PARTS = [
  ["App (Kotlin)", APP, /\.kt$/],
  ["Rust", "rust/robobrain/src", /\.rs$/],
  ["Firmware (ESP32)", "esp32_controller/firmware", /\.(ino|cpp|h)$/],
  ["Simulator (PC)", "simulator", /\.(m?js|html)$/],
  ["Tools", "tools", /\.(ps1|mjs|py)$/],
];
const SKIP = /node_modules|vendor|[\\/]target|[\\/]test|\.test\.|secrets\.h$/;

function files(dir, pattern) {
  return readdirSync(dir).sort().flatMap((name) => {
    const path = join(dir, name).replaceAll("\\", "/");
    if (SKIP.test(path)) return [];
    if (statSync(path).isDirectory()) return files(path, pattern);
    return pattern.test(name) ? [path] : [];
  });
}

/** The first sentence of the first comment that says something, or the names declared in the file. */
function about(text) {
  const doc = text.match(/\/\*\*([\s\S]*?)\*\//) ?? text.match(/^(?:\s*(?:\/\/[/!]?|#)[^\n]*\n)+/);
  const words = (doc?.[1] ?? doc?.[0] ?? "")
    .split("\n").map((l) => l.replace(/^\s*(\*|\/\/[/!]?|#)\s?/, "").trim()).join(" ").replace(/\s+/g, " ").trim();
  const sentence = words.match(/^.*?[.:](?=\s|$)/)?.[0] ?? words;
  if (sentence.length > 8) return sentence.length > 170 ? sentence.slice(0, 167) + "..." : sentence;
  const names = [...text.matchAll(/^(?:pub |data |sealed |enum |internal |abstract |open )*(?:class|object|interface|fun|fn|struct)\s+(\w+)/gm)];
  return names.slice(0, 5).map((m) => m[1]).join(", ");
}

const out = ["# Code map", "",
  "Made by `node tools/code-map.mjs`; do not edit by hand. Find the file here first, then open only that file.", ""];
for (const [title, root, pattern] of PARTS) {
  out.push(`## ${title}: \`${root}/\``, "");
  let folder = null;
  for (const path of files(root, pattern)) {
    const rest = path.slice(root.length + 1);
    const here = rest.includes("/") ? rest.slice(0, rest.lastIndexOf("/")) : ".";
    if (here !== folder) out.push(`**${folder = here}**`);
    const text = readFileSync(path, "utf8").replaceAll("\r\n", "\n");
    out.push(`- \`${rest.split("/").pop()}\` (${text.split("\n").length}): ${about(text).replaceAll("|", "/")}`);
  }
  out.push("");
}
writeFileSync("CODE_MAP.md", out.join("\n"));
