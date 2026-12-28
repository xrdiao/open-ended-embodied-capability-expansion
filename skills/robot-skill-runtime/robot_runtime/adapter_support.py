"""Thin adapter helpers for public workspace resources and dependency modules."""
import hashlib,importlib.util,importlib.metadata,sys
from pathlib import Path
def require_package(name,version):
    if importlib.metadata.version(name)!=version:raise ValueError(f'{name} version must be {version}')
def module(session,skill,file):
    root=next((Path(r).resolve()/skill for r in session.roots if (Path(r)/skill/file).is_file()),None)
    if root is None:raise ValueError('missing authorized dependency '+skill)
    p=(root/file).resolve()
    if not p.is_relative_to(root.resolve()):raise ValueError('dependency outside skill')
    key='_cap_dependency_'+hashlib.sha256((str(p)+hashlib.sha256(p.read_bytes()).hexdigest()).encode()).hexdigest()[:24]
    if key not in sys.modules:
        spec=importlib.util.spec_from_file_location(key,p);m=importlib.util.module_from_spec(spec);sys.modules[key]=m
        try:spec.loader.exec_module(m)
        except BaseException:sys.modules.pop(key,None);raise
    return sys.modules[key]
def resource(session,path):
    p=(session.workspace/path).resolve()
    if not p.is_relative_to(session.workspace) or not p.is_file():raise ValueError('resource must be a file in current workspace')
    return p
