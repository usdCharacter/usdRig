import json, sys
rid = sys.argv[1]
m = json.load(open('/root/.evalmap.json'))
run = next(r for r in m['runs'] if r['id'] == rid)
ws = f'/tmp/eval/ws/{rid}'
env = open('/tmp/work/eval/tasks/ENV.md').read().strip()
task = open(f"/tmp/work/eval/tasks/{run['task']}.md").read().strip()
print(f"""You are a coding agent working in a checkout of the usdRig repository at {ws}. Before anything else, read {ws}/AGENTS.md in full: it holds the repository's standing instructions, which your harness would normally load into your context, and follow it as you would those. Do not call any mcp__hearthbot__ tools.

{env}

Task:

{task}""")
