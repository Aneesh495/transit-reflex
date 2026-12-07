import { build } from "esbuild";
import fs from "node:fs";
import path from "node:path";

fs.mkdirSync("dist", { recursive: true });
for (const file of ["index.html", "styles.css"]) {
  fs.copyFileSync(path.join("public", file), path.join("dist", file));
}

await build({
  entryPoints: ["src/main.ts"],
  bundle: true,
  format: "esm",
  target: "es2022",
  sourcemap: true,
  minify: false,
  outfile: "dist/app.js",
});

console.log("Built web/dist bundle cleanly.");
