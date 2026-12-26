/** Offline QA for generated reports. Exercise our own viewer with a minimal DOM. */
import {readFileSync, statSync} from 'node:fs';
import {dirname, resolve, sep} from 'node:path';
import {fileURLToPath} from 'node:url';
import {runInNewContext} from 'node:vm';
import assert from 'node:assert/strict';

const out = resolve(process.argv[2]), preview = process.argv.includes('--partial');
const reports = resolve(out, 'reports');
const readText = path => readFileSync(path, 'utf8').replaceAll('\r\n', '\n');
const html = readText(resolve(reports, 'index.html'));
const template = readText(resolve(dirname(fileURLToPath(import.meta.url)), 'report.html'));
const viewer = template.split('<script>')[1].split('</script>')[0];
assert.ok(html.includes('<script>' + viewer + '</script>'));
const json = html.split('id="rows">')[1].split('</script>')[0];
const pairs = JSON.parse(json);
assert.equal(new Set(pairs.map(r => r.episode)).size, pairs.length);
if (!preview) assert.equal(pairs.length, 51);

const files = new Set();
const collect = link => {
  if (!link || link.startsWith('#')) return;
  let path = resolve(reports, link);
  if (preview) {
    path = path.replace(out + sep + 'server' + sep, resolve(out, '..', 'server') + sep)
               .replace(out + sep + 'metrics' + sep, resolve(out, '..', 'interim') + sep);
  }
  assert.ok(path.startsWith((preview ? dirname(out) : out) + sep), link);
  files.add(path);
};
for (const [,link] of html.split('<script type="application/json"')[0].matchAll(/(?:href|src)="([^"]*)"/g)) collect(link);

class Element {
  constructor() {
    this.style = {};
    this.value = '';
    this.options = [];
    this.children = [];
  }
  setAttribute() {}
  append(child) { this.children.push(child); }
  replaceChildren() { this.children = []; this.options = []; this.value = ''; }
  add(o) { if (this.length === 0) this.value = o.value; this.options.push(o); }
  get length() { return this.options.length; }
  get selectedIndex() { return this.options.findIndex(o => o.value === this.value); }
  set selectedIndex(i) { this.value = this.options[i].value; }
  set href(p) { collect(p); }
  set src(p) { collect(p); }
}
const explorer = new Element();
const document = {
  querySelector: s => s === '#rows' ? {textContent: json} : explorer,
  createElement: () => new Element(),
};
const Option = class { constructor(label, value) { this.value = value; } };
runInNewContext(viewer, {document, Option}, {timeout: 4000});
const [[result, dir, size, search], [prev, select, next]] = explorer.children.map(e => e.children);
assert.equal(select.length, pairs.length);
for (const r of pairs) {
  select.value = r.episode;
  select.onchange();
  next.onclick();
  prev.onclick();
  assert.equal(select.value, r.episode);
  search.value = r.episode;
  search.oninput();
  assert.equal(select.length, 1);
  search.value = '';
  search.oninput();
}
for (const [control, key] of [[result,'pair'],[dir,'direction'],[size,'size']]) {
  for (const option of control.options) {
    control.value = option.value;
    control.oninput();
    assert.equal(select.length, pairs.filter(r => !control.value || r[key] === control.value).length);
  }
  control.value = '';
  control.oninput();
}
search.value = '_absent_';
search.oninput();
assert.equal(select.length, 0);
const missing = [...files].filter(p => !statSync(p, {throwIfNoEntry:false})?.size);
assert.equal(missing.length, 0, JSON.stringify(missing.slice(0,5)));
console.log('Checked', pairs.length, 'pairs and', files.size, 'local files. All filter paths passed.');
