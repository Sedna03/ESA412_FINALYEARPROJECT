#!/usr/bin/env python3
"""
Tiny thesis research helper for LiDAR SLAM / GPS-denied UAV references.

Examples:
  python thesis_research_agent.py search "LiDAR SLAM GPS-denied environments"
  python thesis_research_agent.py cite "10.1109/MRA.2006.1638022"
  python thesis_research_agent.py selfcheck
"""

from __future__ import annotations

import argparse
import html
import json
import os
import sys
import time
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET


ROOT = "https://api.semanticscholar.org/graph/v1"
FIELDS = "paperId,title,authors,year,citationCount,abstract,venue,publicationVenue,openAccessPdf,externalIds"
CORE_QUERIES = [
    "LiDAR SLAM GPS-denied environments",
    "Autonomous drone navigation LiDAR localization",
    "2D occupancy grid mapping SLAM",
    "IMU integration motion compensation SLAM",
    "Embedded SLAM microcontroller STM32",
    "YDLIDAR 2D LiDAR autonomous systems",
    "Visual-inertial odometry GPS-denied",
    "Real-time SLAM validation performance",
]


def load_env(path=".env.local"):
    if not os.path.exists(path):
        return
    for line in open(path, encoding="utf-8"):
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        k, v = line.split("=", 1)
        os.environ.setdefault(k, v.strip().strip('"'))


def get_json(url, headers=None, timeout=20):
    req = urllib.request.Request(url, headers=headers or {})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.load(r)


def semantic_search(query, limit=8):
    params = urllib.parse.urlencode({"query": query, "limit": limit, "fields": FIELDS})
    headers = {}
    if os.getenv("SEMANTIC_SCHOLAR_API_KEY"):
        headers["x-api-key"] = os.environ["SEMANTIC_SCHOLAR_API_KEY"]
    return get_json(f"{ROOT}/paper/search?{params}", headers=headers).get("data", [])


def arxiv_search(query, limit=5):
    # ponytail: arXiv XML only; add Atom models if this grows beyond CLI summaries.
    terms = "+AND+".join(f"all:{urllib.parse.quote_plus(w)}" for w in query.split()[:5])
    url = f"http://export.arxiv.org/api/query?search_query={terms}&start=0&max_results={limit}"
    time.sleep(0.5)
    with urllib.request.urlopen(url, timeout=20) as r:
        root = ET.fromstring(r.read())
    ns = {"a": "http://www.w3.org/2005/Atom"}
    out = []
    for e in root.findall("a:entry", ns):
        out.append(
            {
                "title": text(e, "a:title", ns),
                "authors": [{"name": a.findtext("a:name", "", ns)} for a in e.findall("a:author", ns)],
                "year": text(e, "a:published", ns)[:4],
                "venue": "arXiv",
                "citationCount": 0,
                "abstract": " ".join(text(e, "a:summary", ns).split()),
                "url": text(e, "a:id", ns),
            }
        )
    return out


def text(node, path, ns):
    return (node.findtext(path, "", ns) or "").strip()


def crossref_by_doi(doi):
    doi = doi.strip().removeprefix("https://doi.org/")
    mail = os.getenv("UNPAYWALL_EMAIL") or "thesis-agent@example.com"
    url = f"https://api.crossref.org/works/{urllib.parse.quote(doi, safe='')}"
    headers = {"User-Agent": f"ThesisResearchAgent (mailto:{mail})"}
    return get_json(url, headers=headers)["message"]


def ieee_from_crossref(m):
    title = html.unescape(first(m.get("title")) or "Untitled")
    authors = ", ".join(format_author(a) for a in m.get("author", [])[:3]) or "Unknown"
    if len(m.get("author", [])) > 3:
        authors += ", et al."
    year = (((m.get("issued") or {}).get("date-parts") or [["n.d."]])[0] or ["n.d."])[0]
    venue = html.unescape(first(m.get("container-title")) or m.get("publisher") or "Unknown venue")
    pages = f", pp. {m['page']}" if m.get("page") else ""
    doi = f", doi: {m['DOI']}" if m.get("DOI") else ""
    return f'{authors}, "{title}," {venue}, {year}{pages}{doi}.'


def first(v):
    return v[0] if isinstance(v, list) and v else v


def format_author(a):
    given = a.get("given", "")
    initials = " ".join(f"{p[0]}." for p in given.replace("-", " ").split() if p)
    return f"{initials} {a.get('family', '')}".strip()


def one_line(s, n=240):
    s = " ".join((s or "").split())
    return s[: n - 1] + "…" if len(s) > n else s


def cmd_search(args):
    seen = set()
    rows = []
    try:
        papers = semantic_search(args.query, args.limit)
    except urllib.error.HTTPError as e:
        papers = []
        print(f"Semantic Scholar unavailable: HTTP {e.code}. Add SEMANTIC_SCHOLAR_API_KEY or retry later.")
    for p in papers:
        key = p.get("paperId") or p.get("title")
        if key in seen:
            continue
        seen.add(key)
        doi = (p.get("externalIds") or {}).get("DOI")
        rows.append(
            (
                p.get("citationCount") or 0,
                f"- {p.get('title')} ({p.get('year')})\n"
                f"  Authors: {', '.join(a.get('name', '') for a in p.get('authors', [])[:4])}\n"
                f"  Venue: {p.get('venue') or 'Unknown'} | Citations: {p.get('citationCount') or 0}\n"
                f"  DOI/PDF: {doi or 'n/a'} | {(p.get('openAccessPdf') or {}).get('url') or 'no OA PDF found'}\n"
                f"  Abstract: {one_line(p.get('abstract'))}"
            )
        )
    for _, row in sorted(rows, reverse=True):
        print(row)
    if args.arxiv:
        print("\narXiv:")
        try:
            arxiv = arxiv_search(args.query, min(args.limit, 5))
        except urllib.error.HTTPError as e:
            print(f"arXiv unavailable: HTTP {e.code}. Retry later.")
            return
        for p in arxiv:
            print(f"- {p['title']} ({p['year']})\n  Link: {p['url']}\n  Abstract: {one_line(p['abstract'])}")


def cmd_cite(args):
    m = crossref_by_doi(args.doi)
    print(ieee_from_crossref(m))
    print(f"https://doi.org/{m['DOI']}")


def cmd_selfcheck(_args):
    assert "H. Durrant-Whyte" in ieee_from_crossref(
        {
            "title": ["Simultaneous localization and mapping: part I"],
            "author": [{"given": "Hugh", "family": "Durrant-Whyte"}],
            "issued": {"date-parts": [[2006]]},
            "container-title": ["IEEE Robotics & Automation Magazine"],
            "DOI": "10.1109/MRA.2006.1638022",
        }
    )
    assert CORE_QUERIES[0].startswith("LiDAR SLAM")
    print("ok")


def main():
    load_env()
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(required=True)
    s = sub.add_parser("search")
    s.add_argument("query")
    s.add_argument("--limit", type=int, default=8)
    s.add_argument("--arxiv", action="store_true")
    s.set_defaults(func=cmd_search)
    c = sub.add_parser("cite")
    c.add_argument("doi")
    c.set_defaults(func=cmd_cite)
    sc = sub.add_parser("selfcheck")
    sc.set_defaults(func=cmd_selfcheck)
    args = ap.parse_args()
    args.func(args)


if __name__ == "__main__":
    try:
        main()
    except urllib.error.HTTPError as e:
        print(f"HTTP {e.code}: {e.reason}", file=sys.stderr)
        sys.exit(1)
