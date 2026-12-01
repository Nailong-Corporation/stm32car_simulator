// Curve-gallery robustness matrix.
// Usage examples:
//   node tests/robustness.mjs                       # all profiles, ESC on, nominal + fluctuating physics
//   node tests/robustness.mjs --profile=1 --seeds=4 --downforce=1
//   node tests/robustness.mjs --model=ideal --esc=0
// Options:
//   --profile=1|2|3|all   speed profile (1 stable, 2 fast, 3 extreme)
//   --esc=0|1             firmware ESC_ENABLED (fan on/off)
//   --model=friction|ideal
//   --downforce=N         fixed fan downforce in newtons (default: follow ESC throttle 1..5 N)
//   --seeds=K             number of fluctuation seeds (0 = no fluctuation)
//   --mus=0.75 --muk=0.55 --mass=0.2
//   --filter=substr       only run gallery cases whose id contains substr
import { createServer } from 'vite';

const args = Object.fromEntries(
  process.argv.slice(2).map((a) => {
    const [k, v] = a.replace(/^--/, '').split('=');
    return [k, v ?? '1'];
  })
);

const server = await createServer({
  server: { middlewareMode: true },
  logLevel: 'error',
  cacheDir: '.vite-test-cache',
  optimizeDeps: { noDiscovery: true, include: [] },
});
try {
  const { runGalleryCase } = await server.ssrLoadModule('/tests/lib/gallery_runner.ts');
  const { curveGalleryCases } = await server.ssrLoadModule('/src/track/curve_gallery.ts');
  const { SPEED_PROFILE_TABLES } = await server.ssrLoadModule('/src/sim/config.ts');
  // Tuning overrides (exploration only): --line=V --hold=V apply to the selected profiles.
  for (const id of Object.keys(SPEED_PROFILE_TABLES)) {
    const t = SPEED_PROFILE_TABLES[id];
    if (args.line !== undefined) {
      t.line_speed_esc_cm_s = Number(args.line);
      t.line_speed_no_esc_cm_s = Number(args.line);
    }
    if (args.hold !== undefined) {
      t.hold_speed_esc_cm_s = Number(args.hold);
      t.hold_speed_no_esc_cm_s = Number(args.hold);
    }
  }
  const profiles = (args.profile ?? 'all') === 'all' ? [1, 2, 3] : [Number(args.profile)];
  const esc = (args.esc ?? '1') !== '0';
  const seeds = Number(args.seeds ?? 3);
  const filter = args.filter ?? '';
  const cases = curveGalleryCases().filter((c) => c.id.includes(filter));
  const basePhysics = {
    model: args.model ?? 'friction',
    mu_static: Number(args.mus ?? 0.75),
    mu_kinetic: Number(args.muk ?? 0.55),
    mass_kg: Number(args.mass ?? 0.2),
    ...(args.downforce !== undefined
      ? { downforce_source: 'fixed', downforce_fixed_n: Number(args.downforce) }
      : {}),
  };
  for (const profile of profiles) {
    let pass = 0;
    let total = 0;
    let timeSum = 0;
    const fails = [];
    const conditions = seeds > 0
      ? Array.from({ length: seeds }, (_, i) => ({ ...basePhysics, fluctuation_enabled: true, fluct_seed: 1000 + i }))
      : [{ ...basePhysics, fluctuation_enabled: false }];
    for (const c of cases) {
      let caseTime = 0;
      let casePass = 0;
      const caseFails = [];
      for (const physics of conditions) {
        const r = runGalleryCase(c, { profile, esc, physics });
        total++;
        if (r.passed) {
          pass++;
          casePass++;
          caseTime += r.time_s;
        } else {
          caseFails.push(`${physics.fluct_seed ?? '-'}:${r.reason}`);
        }
      }
      const avg = casePass ? caseTime / casePass : NaN;
      if (casePass) timeSum += avg;
      if (caseFails.length) fails.push(`${c.id}[${caseFails.join(',')}]`);
      if (args.verbose) {
        console.log(`  p${profile} ${c.id.padEnd(22)} ${casePass}/${conditions.length} avg=${avg.toFixed(2)}s`);
      }
    }
    console.log(
      `profile=${profile} esc=${esc ? 1 : 0} model=${basePhysics.model} downforce=${args.downforce ?? 'esc'} ` +
        `pass=${pass}/${total} (${((100 * pass) / total).toFixed(1)}%) sumAvgTime=${timeSum.toFixed(2)}s`
    );
    if (fails.length) console.log('  FAIL: ' + fails.join(' '));
  }
} finally {
  await server.close();
}
