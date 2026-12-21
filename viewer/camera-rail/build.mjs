import { readFile, writeFile } from 'node:fs/promises';
import { build } from 'esbuild';

const read = (file) => readFile(new URL(file, import.meta.url), 'utf8');
const result = await build({
  absWorkingDir: import.meta.dirname,
  entryPoints: ['viewer.js'],
  bundle: true,
  write: false,
  minify: true,
  legalComments: 'none',
});
const licenses = await Promise.all(
  ['three', 'fflate'].map((pkg) => read('node_modules/' + pkg + '/LICENSE')),
);
const geometry = await readFile(new URL('scene.json.gz', import.meta.url), 'base64');
const template = await read('main.html');
const code = result.outputFiles[0].text;
if (template.split('/*BUNDLE*/').length !== 2 || code.split('GEODATA').length !== 2) {
  throw new Error('Expected a single bundle marker and a single geometry marker');
}
const script =
  '/*' +
  licenses.join('\n') +
  '*/\n' +
  code.replace('GEODATA', geometry).replaceAll('</script', '<\\/script');
const html = template.replace('/*BUNDLE*/', () => script);
const output = 'Camera-rail.html';
if (process.argv.includes('--check')) {
  if (html !== (await read(output))) throw new Error('Outdated viewer. Run npm run build.');
  console.log('The standalone viewer matches the source and scene.');
} else {
  await writeFile(new URL(output, import.meta.url), html);
}
