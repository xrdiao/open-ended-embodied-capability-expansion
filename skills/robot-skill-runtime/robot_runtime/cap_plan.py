"""Resolve typed capability dependencies without loading skill implementations."""
from dataclasses import dataclass
import re


TYPE = re.compile(r'[A-Za-z][A-Za-z0-9_.-]*\Z')


def type_name(value):
    value = value.strip()
    return value[5:] if value.lower().startswith('type:') else value


def declared_types(items):
    typed = [type_name(s) for s in items if s.lower().startswith('type:')]
    return list(dict.fromkeys(typed or [s for s in items if TYPE.fullmatch(s)]))


@dataclass
class Need:
    node: dict
    missing: set
    candidates: set
    cycles: set

    @property
    def ready(self):
        return not (self.missing or self.candidates or self.cycles)


class DependencyPlan:
    def __init__(self, rows, supplied=()):
        self.rows = {row['name']: row for row in rows}
        self.supplied = {type_name(t).casefold() for t in supplied}
        self.providers = {}
        for name, row in self.rows.items():
            for t in declared_types(row['provides']):
                self.providers.setdefault(t.casefold(), []).append(name)

    def ability(self, name, stack):
        row = self.rows[name]
        needs = [self.resolve_type(t, stack) for t in declared_types(row['requires'])]
        node = dict(ability=name, entry_status=row['entry_status'], ready=row['entry_status']=='callable'
                    and all(n.ready for n in needs), requires=[n.node for n in needs])
        return Need(node, set().union(*(n.missing for n in needs)),
                    set().union(*(n.candidates for n in needs)),
                    set().union(*(n.cycles for n in needs)))

    def resolve_type(self, value, stack=()):
        name = type_name(value)
        key = name.casefold()
        if key in self.supplied:
            return Need(dict(type=name, status='supplied'), set(), set(), set())
        if key in stack:
            return Need(dict(type=name, status='cycle'), set(), set(), {name})
        providers = self.providers.get(key, ()) or tuple(p for p in self.rows if p.casefold() == key)
        if not providers:
            return Need(dict(type=name,status='no_provider'), {name}, set(), set())
        paths = [self.ability(p, (*stack,key)) for p in providers]
        order = lambda x: (not x.node['ready'], bool(x.cycles), len(x.missing), len(x.candidates),
                           x.node['entry_status']!='callable', x.node['ability'])
        best = min(paths, key=order)
        described_only = all(self.rows[p]['entry_status']!='callable' for p in providers)
        selected_described=best.node['entry_status']!='callable'
        status = 'ready' if best.node['ready'] else 'described_only' if described_only else 'blocked'
        node = dict(type=name,status=status,provider=best.node,selected_described=selected_described,
                    alternatives=[dict(ability=x.node['ability'],entry_status=x.node['entry_status'],
                                       ready=x.node['ready']) for x in sorted(paths,key=order) if x is not best])
        return Need(node,best.missing,best.candidates|({name} if described_only else set()),best.cycles)

    def plan(self,target):
        if not isinstance(target,str) or not target.strip():
            raise ValueError('provide a capability name or type')
        result=self.ability(target,()) if target in self.rows else self.resolve_type(target)
        return dict(target=target,ready=result.node.get('ready',result.ready),chain=result.node,
                    no_provider=sorted(result.missing),described_only=sorted(result.candidates),
                    cycles=sorted(result.cycles))

    def annotate(self, rows):
        for row in rows:
            result=self.plan(row['name'])
            row['unmet_dependencies']={key:result[key] for key in ('no_provider','described_only','cycles')}
        return rows
