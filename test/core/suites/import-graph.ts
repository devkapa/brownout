/**
 * The test tree's static import graph, shared by vitest.core-suites.config.ts
 * (whose modules the engine alias applies to) and engine-alias.test.ts (which
 * holds that none of them is left a classic engine). Paths are
 * repository-relative.
 */
import { existsSync, readFileSync, statSync } from "node:fs";
import path from "node:path";

/** `import … from`, `export … from`, a side-effect import and `import()`, all relative. `import type` brings no module. */
const IMPORT = /^(?:import|export)\s+(type\s+)?(?:[^;'"]*?from\s+)?["'](\.{1,2}\/[^"']+)["']|\bimport\(\s*["'](\.{1,2}\/[^"']+)["']\s*\)/gm;

/** A module's relative value imports, as repository-relative .ts paths. */
export function valueImports(root: string, file: string): string[] {
  const text = readFileSync(path.join(root, file), "utf8");
  const out: string[] = [];
  for (const m of text.matchAll(IMPORT)) {
    // `typeof import("…")` is a type; so is an `import type` / `export type` statement.
    if (m[1] || (m[3] && /typeof\s+$/.test(text.slice(Math.max(0, m.index - 16), m.index)))) continue;
    const spec = path.posix.join(path.posix.dirname(file), (m[2] ?? m[3])!);
    const found = [spec.replace(/\.js$/, ".ts"), spec, `${spec}.ts`, `${spec}/index.ts`].find((candidate) => {
      const full = path.join(root, candidate);
      return existsSync(full) && statSync(full).isFile();
    });
    if (found) out.push(found);
  }
  return out;
}

/**
 * The suite files and every test-tree helper they reach by value import. The
 * core-suites stand-ins (test/core/suites/) are left out: they sit on the real
 * modules on purpose.
 */
export function suiteModules(root: string, suiteFiles: readonly string[]): string[] {
  const seen = new Set<string>(suiteFiles);
  // A Set's iteration visits what is added while it runs, so this walks the whole graph.
  for (const file of seen) {
    for (const dep of valueImports(root, file)) {
      if (dep.startsWith("test/") && !dep.startsWith("test/core/suites/")) seen.add(dep);
    }
  }
  return [...seen];
}
