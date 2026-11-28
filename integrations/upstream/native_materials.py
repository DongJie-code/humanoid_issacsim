"""Find texture defaults inside original MDL files, beyond USD references."""
from pathlib import Path
import re
from urllib.parse import quote, unquote, urlsplit

PROD = "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/"
HOST = urlsplit(PROD).hostname
TEXTURE = re.compile(r'"([^"\r\n]+\.(?:png|jpe?g|exr|tiff?|dds|ies))"', re.IGNORECASE)


def mdl_texture_dependencies(path, mirror):
    mirror = Path(mirror).resolve()
    found = {}
    for resource in TEXTURE.findall(Path(path).read_text(errors="replace")):
        if "://" in resource:
            parsed = urlsplit(resource)
            if parsed.hostname != HOST or not resource.startswith(PROD):
                raise ValueError(f"MDL texture outside the original asset mirror: {resource}")
            target = mirror / unquote(resource.removeprefix(PROD))
        else:
            target = Path(path).parent / resource
        target = target.resolve()
        relative = target.relative_to(mirror)
        found[target] = PROD + quote(relative.as_posix(), safe="/._-")
    return found
