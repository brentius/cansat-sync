"""Verify the documentation relocation without running or altering flight code."""
from collections import deque
import ast
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
from urllib.parse import unquote

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[3]
LINK = re.compile(r'(!?\[[^\]\n]*\]\()(<[^>\n]+>|[^\s)]+)')
EXTERNAL = re.compile(r'^[A-Za-z][A-Za-z0-9+.-]*:')


def code_ast(content):
    tree = ast.parse(content)
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            if node.body and isinstance(node.body[0], ast.Expr) and isinstance(node.body[0].value, ast.Constant) and isinstance(node.body[0].value.value, str):
                node.body.pop(0)
    return ast.dump(tree, include_attributes=False)


def run(*args):
    return subprocess.check_output(args, cwd=ROOT, text=True, encoding='utf-8')


def rel(path):
    return path.relative_to(ROOT).as_posix()


def headings(text):
    fence = None
    for line in text.splitlines():
        marker = re.match(r'^\s*(`{3,}|~{3,})', line)
        if marker:
            char = marker[1][0]
            fence = None if fence == char else char if fence is None else fence
        elif fence is None:
            match = re.match(r'^#{1,6} (.+?)(?: +#+)?$', line)
            if match:
                yield match[1]


def anchors(path):
    if path.suffix != '.md':
        return None
    seen = {}
    result = set()
    for title in headings(path.read_text(encoding='utf-8')):
        slug = re.sub(r'[^\w\- ]', '', re.sub(r'<[^>]*>', '', title).lower()).replace(' ', '-')
        count = seen.get(slug, 0)
        seen[slug] = count + 1
        result.add(slug + (f'-{count}' if count else ''))
    return result


def without_fences(text):
    fence = None
    for line in text.splitlines():
        marker = re.match(r'^\s*(`{3,}|~{3,})', line)
        if marker:
            char = marker[1][0]
            fence = None if fence == char else char if fence is None else fence
        elif fence is None:
            yield line


def main():
    record = json.loads(Path(__file__).with_name('relocation.json').read_text(encoding='utf-8'))
    moves = record['moves']
    assert len(moves) == 25
    assert all(not (ROOT / old).exists() and (ROOT / new).is_file() for old, new in moves.items())

    protected = {p: value for p, value in record['protected_sha256'].items() if p not in {'wiki/history/README.md', 'wiki/history/working_materials/README.md'}}
    for name, value in protected.items():
        assert hashlib.sha256((ROOT / name).read_bytes()).hexdigest() == value, name
    assert not (ROOT / '.gitignore').exists(), 'Preserve the pre-existing .gitignore deletion'

    # Prove every original document section survived; added contents are not headings.
    heading_checks = []
    for old, new in moves.items():
        if old.endswith('.md'):
            original = run('git', 'show', 'HEAD:' + old)
            assert list(headings(original)) == list(headings((ROOT / new).read_text(encoding='utf-8'))), new
            heading_checks.append(new)

    original_tex = run('git', 'show', 'HEAD:wiki/cansat_mathematics.tex')
    expected_tex = original_tex
    for old, new in moves.items():
        expected_tex = expected_tex.replace(old, new).replace(old.replace('_', r'\_'), new.replace('_', r'\_'))
    expected_tex = expected_tex.replace('run:design_baseline.md', 'run:../mission/design_baseline.md')
    assert expected_tex == (ROOT / 'wiki/mathematics/cansat_mathematics.tex').read_text(encoding='utf-8'), 'LaTeX changed beyond reference paths'

    tracked = [ROOT / p for p in run('git', 'ls-files').splitlines()]
    immutable_md = {p for p in protected if p.endswith('.md')}
    files = {p for p in tracked if p.is_file() and p.suffix == '.md' and not rel(p).startswith('sim/')}
    files.update((ROOT / 'wiki').rglob('*.md'))
    files.update((ROOT / 'BOTS/PLANS').glob('*.md'))
    files.update((ROOT / 'sim').rglob('README.md'))
    files = {p for p in files if rel(p) not in immutable_md}
    graph = {}
    missing = []
    bad_anchors = []
    links_checked = 0
    anchor_cache = {}
    for source in sorted(files):
        graph[source] = set()
        text = '\n'.join(without_fences(source.read_text(encoding='utf-8')))
        for match in LINK.finditer(text):
            target = match[2].strip('<>')
            if EXTERNAL.match(target):
                continue
            name, _, fragment = target.partition('#')
            path = (source.parent / unquote(name.split('?', 1)[0])).resolve() if name else source
            links_checked += 1
            if not path.exists():
                missing.append({'source': rel(source), 'target': target})
                continue
            if path.is_dir():
                path = path / 'README.md' if (path / 'README.md').exists() else path
            graph[source].add(path)
            if fragment and path.suffix == '.md':
                if path not in anchor_cache:
                    anchor_cache[path] = anchors(path)
                if unquote(fragment) not in anchor_cache[path]:
                    bad_anchors.append({'source': rel(source), 'target': target})

    reached = set()
    queue = deque([ROOT / 'wiki/README.md'])
    while queue:
        path = queue.popleft()
        if path in reached:
            continue
        reached.add(path)
        queue.extend(graph.get(path, []))
    unreachable = [p for p in moves.values() if ROOT / p not in reached]

    changed_python = [p for p in run('git', 'diff', '--name-only', '--', '*.py').splitlines()]
    for name in changed_python:
        assert code_ast(run('git', 'show', 'HEAD:' + name)) == code_ast((ROOT / name).read_text(encoding='utf-8')), name
    raw_outputs = [rel(p) for p in tracked if rel(p).startswith('sim/') and '/results/' in rel(p) and p.name != 'README.md']
    assert not run('git', 'diff', '--name-only', '--', *raw_outputs).strip(), 'Retained results changed'

    # Archived snapshots intentionally preserve their old relative links.
    archived_missing = []
    for name in immutable_md:
        if not name.startswith('wiki/history/'):
            continue
        source = ROOT / name
        for match in LINK.finditer(source.read_text(encoding='utf-8')):
            target = match[2].strip('<>')
            if not EXTERNAL.match(target) and not target.startswith('#'):
                if not (source.parent / unquote(target.split('#', 1)[0])).exists():
                    archived_missing.append({'source': name, 'target': target})

    report = {'baseline_revision': record['baseline_revision'], 'relocated_documents': len(moves),
              'wiki_top_level_files': sorted(p.name for p in (ROOT / 'wiki').iterdir() if p.is_file()),
              'markdown_files_checked': len(files), 'local_links_and_anchors_checked': links_checked,
              'missing_active_file_targets': missing, 'missing_active_heading_anchors': bad_anchors,
              'unreachable_relocated_documents': unreachable, 'documents_with_original_headings_preserved': len(heading_checks), 'latex_changes_limited_to_reference_paths': True,
              'protected_files_byte_identical': len(protected), 'python_files_with_only_documentation_changes': changed_python,
              'tracked_retained_output_files_unchanged': len(raw_outputs),
              'preserved_archive_missing_links': archived_missing,
              'not_run': ['Flight tests or hardware checks', 'Simulation reruns', 'LaTeX/PDF build', 'Drive re-verification']}
    output = Path(__file__).with_name('verification.json')
    tmp = output.with_suffix('.tmp')
    tmp.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    tmp.replace(output)
    print(json.dumps(report, indent=2))
    assert not missing and not bad_anchors and not unreachable


if __name__ == '__main__':
    main()
