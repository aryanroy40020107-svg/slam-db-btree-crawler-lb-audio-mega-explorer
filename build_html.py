#!/usr/bin/env python3
import difflib
import html
import json
import os
import pathlib
import re
import sys
from collections import defaultdict

MAX_SITE_BYTES = 880 * 1024 * 1024  # Safely below GitHub Pages 1 GB limit

VERSION_META = [
    # --- 1. ROBOTICS & SLAM (ORB-SLAM2/3 + Cartographer + ROS 2 rclcpp — 6 Milestones) ---
    {"tag": "orbslam2-2017", "era": "ORB-SLAM2 (2017 Birth): Monocular/Stereo/RGB-D ORB Tracking & Loop Closing", "notes": "Real-time feature-based SLAM: ORB extraction, local bundle adjustment, and DBoW2 loop closure.", "repo_label": "raulmur/ORB_SLAM2", "start_files": ["src/Tracking.cc", "src/LocalMapping.cc", "src/LoopClosing.cc", "src/Optimizer.cc"]},
    {"tag": "orbslam3-2021", "era": "ORB-SLAM3 (2021 Breakthrough): Tight Visual-Inertial IMU & Multi-Map Atlas", "notes": "Added IMU preintegration on manifold and multi-session Atlas map merging.", "repo_label": "UZ-SLAMLab/ORB_SLAM3", "start_files": ["src/Tracking.cc", "src/ImuTypes.cc", "src/Atlas.cc", "src/Optimizer.cc"]},
    {"tag": "cartographer-1.0", "era": "Cartographer 1 (Google Birth): Submap LiDAR Scan-Matching & Sparse Pose Graph", "notes": "Real-time 2D/3D LiDAR-IMU SLAM using branch-and-bound scan matching and Ceres pose graph.", "repo_label": "cartographer-project/cartographer", "start_files": ["cartographer/mapping/internal/2d/pose_graph_2d.cc", "cartographer/mapping/internal/2d/scan_matching/correlative_scan_matcher_2d.cc"]},
    {"tag": "cartographer-latest", "era": "Cartographer 2 (Modern): Production 2D/3D Submap & Loop-Closure SLAM", "notes": "Modern Google Cartographer C++ SLAM engine with submap probability grids and global optimization.", "repo_label": "cartographer-project/cartographer", "start_files": ["cartographer/mapping/internal/2d/pose_graph_2d.cc", "cartographer/mapping/map_builder.cc"]},
    {"tag": "ros2-foxy", "era": "ROS 2 rclcpp 1 (2020 LTS):DDS Executors & Intra-Process Zero-Copy", "notes": "Real-time C++ robotics middleware replacing ROS1 master with DDS discovery and callback groups.", "repo_label": "ros2/rclcpp", "start_files": ["rclcpp/src/rclcpp/executor.cpp", "rclcpp/src/rclcpp/node.cpp"]},
    {"tag": "ros2-latest", "era": "ROS 2 rclcpp 2 (Modern): Multi-Threaded & Events Executors", "notes": "Modern ROS 2 C++ runtime with lock-free wait-sets, timers, and zero-copy loaned messages.", "repo_label": "ros2/rclcpp", "start_files": ["rclcpp/src/rclcpp/executor.cpp", "rclcpp/src/rclcpp/executors/multi_threaded_executor.cpp"]},

    # --- 2. DATABASE STORAGE ENGINES, SQL COMPILERS & B-TREE / B+TREE INTERNALS (10 Milestones) ---
    {"tag": "sqlite-3.8", "era": "SQLite 1 (Classic): C B-Tree/B+Tree Pager & VDBE SQL Bytecode VM", "notes": "Next-gen query planner (NGQP), B+Tree cursor traversal (btree.c), and VDBE register VM (vdbe.c).", "repo_label": "sqlite/sqlite", "start_files": ["src/btree.c", "src/vdbe.c", "src/pager.c", "src/select.c"]},
    {"tag": "sqlite-3.35", "era": "SQLite 2 (2021): WAL Checkpointing, RETURNING & Materialized CTEs", "notes": "Write-Ahead Logging (wal.c), B+Tree page split/balance, and SQL-to-VDBE opcode compiler.", "repo_label": "sqlite/sqlite", "start_files": ["src/btree.c", "src/vdbe.c", "src/wal.c", "src/where.c"]},
    {"tag": "sqlite-latest", "era": "SQLite 3 (Modern): Production B-Tree/B+Tree Engine & VDBE SQL Compiler", "notes": "World's most deployed SQL engine: B-tree/B+tree page management, WAL, and VDBE bytecode VM.", "repo_label": "sqlite/sqlite", "start_files": ["src/btree.c", "src/vdbe.c", "src/pager.c", "src/where.c"]},
    {"tag": "mysql-5.7", "era": "MySQL 5.7 (Classic): InnoDB Clustered B+Tree Index & SQL Optimizer", "notes": "InnoDB clustered B+Tree page splits/cursors (btr0btr.cc, btr0cur.cc), buffer pool LRU, and SQL optimizer.", "repo_label": "mysql/mysql-server", "start_files": ["storage/innobase/btr/btr0btr.cc", "storage/innobase/btr/btr0cur.cc", "sql/sql_optimizer.cc"]},
    {"tag": "mysql-8.0", "era": "MySQL 8.0 (Breakthrough): Volcano Iterator Executor & InnoDB Latch-Splitting", "notes": "Replaced legacy join execution with C++ Volcano iterators (sql/iterators/) and atomic data dictionary.", "repo_label": "mysql/mysql-server", "start_files": ["storage/innobase/btr/btr0cur.cc", "sql/iterators/row_iterator.h", "sql/sql_optimizer.cc"]},
    {"tag": "mysql-latest", "era": "MySQL Latest (Modern): Hypergraph Join Optimizer & InnoDB B+Tree Engine", "notes": "Modern MySQL C++ SQL compiler, hypergraph cost-based optimizer, and InnoDB B+Tree storage engine.", "repo_label": "mysql/mysql-server", "start_files": ["storage/innobase/btr/btr0btr.cc", "storage/innobase/btr/btr0cur.cc", "sql/join_optimizer/join_optimizer.cc"]},
    {"tag": "rocksdb-5.0", "era": "RocksDB 1 (2017): LSM-Tree MemTable SkipList & SSTable B-Tree Index Blocks", "notes": "Meta's write-optimized LSM-Tree combining lock-free SkipLists with partitioned B-Tree SSTable indexes.", "repo_label": "facebook/rocksdb", "start_files": ["db/db_impl/db_impl.cc", "table/block_based/block_based_table_reader.cc"]},
    {"tag": "rocksdb-7.0", "era": "RocksDB 2 (2022): Tiered Compaction & Prefix Bloom/B-Tree Block Cache", "notes": "High-throughput compaction scheduling, ribbon filters, and clock/LRU block cache.", "repo_label": "facebook/rocksdb", "start_files": ["db/compaction/compaction_job.cc", "table/block_based/block_based_table_reader.cc"]},
    {"tag": "rocksdb-latest", "era": "RocksDB 3 (Modern): Production LSM-Tree, SSTable Index & Compaction Engine", "notes": "Modern RocksDB powering TiKV, CockroachDB, MyRocks, and Kafka Streams state stores.", "repo_label": "facebook/rocksdb", "start_files": ["db/db_impl/db_impl.cc", "db/compaction/compaction_job.cc", "table/block_based/block_based_table_reader.cc"]},
    {"tag": "postgres-12", "era": "PostgreSQL 12 (Breakthrough): Lehmans-Yao B-Tree Suffix Truncation & Heap", "notes": "Industrial B-Tree index deduplication/pivot truncation (nbtinsert.c, nbtsearch.c) & SQL planner.", "repo_label": "postgres/postgres", "start_files": ["src/backend/access/nbtree/nbtinsert.c", "src/backend/access/nbtree/nbtsearch.c", "src/backend/optimizer/plan/planner.c"]},
    {"tag": "postgres-latest", "era": "PostgreSQL Latest (Modern): Production B-Tree Index, MVCC & SQL Compiler", "notes": "Modern PostgreSQL C query planner, executor, and concurrent Lehman-Yao B-Tree access method.", "repo_label": "postgres/postgres", "start_files": ["src/backend/access/nbtree/nbtinsert.c", "src/backend/access/nbtree/nbtsearch.c", "src/backend/executor/execMain.c"]},
    {"tag": "lmdb-latest", "era": "LMDB (Hidden Gem): Single-File Copy-on-Write B+Tree & Zero-Copy mmap()", "notes": "Symas Lightning Memory-Mapped Database: lock-free MVCC copy-on-write B+Tree in pure C (mdb.c).", "repo_label": "LMDB/lmdb", "start_files": ["libraries/liblmdb/mdb.c", "libraries/liblmdb/lmdb.h"]},

    # --- 3. OPEN-SOURCE WEB CRAWLERS & DISTRIBUTED FRONTIER SCHEDULERS (6 Milestones) ---
    {"tag": "scrapy-1.0", "era": "Scrapy 1 (2015 Birth): Twisted Async Reactor Crawler & URL Frontier", "notes": "Event-driven Python web crawler engine, priority disk/memory queue scheduler, and dupefilter.", "repo_label": "scrapy/scrapy", "start_files": ["scrapy/core/engine.py", "scrapy/core/scheduler.py", "scrapy/dupefilters.py"]},
    {"tag": "scrapy-2.5", "era": "Scrapy 2 (2021): Asyncio Reactor & Concurrent Downloader Middleware", "notes": "Integrated Python asyncio event loops alongside Twisted deferreds for high-concurrency crawling.", "repo_label": "scrapy/scrapy", "start_files": ["scrapy/core/engine.py", "scrapy/core/downloader/__init__.py", "scrapy/core/scheduler.py"]},
    {"tag": "scrapy-latest", "era": "Scrapy 3 (Modern): Production Async Web Crawler, Spider & Frontier Engine", "notes": "Modern Scrapy architecture: ExecutionEngine, Scheduler priority queues, and HTTP/2 downloader.", "repo_label": "scrapy/scrapy", "start_files": ["scrapy/core/engine.py", "scrapy/core/scheduler.py", "scrapy/core/scraper.py"]},
    {"tag": "nutch-1.15", "era": "Apache Nutch 1 (Classic): Hadoop CrawlDb, Generator & Fetcher Pipeline", "notes": "Web-scale distributed crawler managing billions of URLs via CrawlDb, Fetcher, and LinkDb.", "repo_label": "apache/nutch", "start_files": ["src/java/org/apache/nutch/crawl/Generator.java", "src/java/org/apache/nutch/fetcher/Fetcher.java"]},
    {"tag": "nutch-1.19", "era": "Apache Nutch 2 (2022): ScoringFilters, WebGraph & HostDb Politeness", "notes": "Adaptive fetch scheduling, domain politeness queues, and link-graph scoring.", "repo_label": "apache/nutch", "start_files": ["src/java/org/apache/nutch/crawl/CrawlDb.java", "src/java/org/apache/nutch/fetcher/FetcherThread.java"]},
    {"tag": "nutch-latest", "era": "Apache Nutch 3 (Modern): Production Web-Scale Crawler & Indexing Pipeline", "notes": "Modern Apache Nutch distributed frontier generator, multi-threaded fetcher, and parser.", "repo_label": "apache/nutch", "start_files": ["src/java/org/apache/nutch/crawl/Generator.java", "src/java/org/apache/nutch/fetcher/FetcherThread.java"]},

    # --- 4. L4/L7 LOAD BALANCERS, REVERSE PROXIES & CONNECTION SCHEDULERS (8 Milestones) ---
    {"tag": "haproxy-1.8", "era": "HAProxy 1 (Classic): Multi-Threaded Event Loop & Consistent Hash LB", "notes": "Pure C high-speed L4/L7 load balancer: consistent hashing (lb_chash.c) and least-conn (lb_fwlc.c).", "repo_label": "haproxy/haproxy", "start_files": ["src/proxy.c", "src/backend.c", "src/lb_chash.c", "src/lb_fwlc.c"]},
    {"tag": "haproxy-2.4", "era": "HAProxy 2 (2021): Ring-Buffer Zero-Copy Forwarding & HTTP/2 Multiplexer", "notes": "Lockless ring buffers, dynamic server addition, and end-to-end HTTP/2 + gRPC load balancing.", "repo_label": "haproxy/haproxy", "start_files": ["src/proxy.c", "src/backend.c", "src/lb_chash.c", "src/mux_h2.c"]},
    {"tag": "haproxy-latest", "era": "HAProxy 3 (Modern): Industrial C L4/L7 Load Balancer & QUIC/HTTP3 Engine", "notes": "Modern HAProxy C event-driven scheduler, health-check engine, and consistent-hash algorithms.", "repo_label": "haproxy/haproxy", "start_files": ["src/proxy.c", "src/backend.c", "src/lb_chash.c", "src/lb_map.c"]},
    {"tag": "envoy-v1.18", "era": "Envoy 1 (2021): C++ L7 Cloud-Native Edge Proxy, xDS & Maglev Hashing", "notes": "Worker-thread-per-core C++ proxy featuring Maglev consistent hashing and xDS dynamic config.", "repo_label": "envoyproxy/envoy", "start_files": ["source/common/upstream/maglev_lb.cc", "source/common/upstream/ring_hash_lb.cc", "source/common/http/conn_manager_impl.cc"]},
    {"tag": "envoy-v1.28", "era": "Envoy 2 (2023): HTTP/3 QUIC, Adaptive Concurrency & Outlier Detection", "notes": "Circuit breaking, passive/active health outlier detection, and subset load balancing.", "repo_label": "envoyproxy/envoy", "start_files": ["source/common/upstream/load_balancer_impl.cc", "source/common/upstream/maglev_lb.cc"]},
    {"tag": "envoy-latest", "era": "Envoy 3 (Modern): Production Service-Mesh & L4/L7 Load-Balancing Core", "notes": "Modern Envoy C++ upstream cluster manager, Maglev/RingHash balancers, and HTTP filter chains.", "repo_label": "envoyproxy/envoy", "start_files": ["source/common/upstream/load_balancer_impl.cc", "source/common/upstream/maglev_lb.cc", "source/common/http/conn_manager_impl.cc"]},
    {"tag": "nginx-1.18", "era": "NGINX 1 (Classic): Master-Worker Event-Driven Reverse Proxy & Upstream LB", "notes": "Pure C asynchronous epoll/kqueue event loop, round-robin/ip-hash upstream balancer, and slab pool.", "repo_label": "nginx/nginx", "start_files": ["src/http/ngx_http_upstream.c", "src/http/ngx_http_upstream_round_robin.c", "src/event/ngx_event.c"]},
    {"tag": "nginx-latest", "era": "NGINX 2 (Modern): Production C Reverse Proxy, HTTP/3 & Upstream Balancer", "notes": "Modern NGINX C core event engine, upstream load-balancing modules, and shared-memory zones.", "repo_label": "nginx/nginx", "start_files": ["src/http/ngx_http_upstream.c", "src/http/ngx_http_upstream_round_robin.c", "src/event/ngx_event.c"]},

    # --- 5. AUDIO, SPEECH RECOGNITION (ASR) & NEURAL TTS ENGINES (7 Milestones) ---
    {"tag": "whisper-2022", "era": "OpenAI Whisper 1 (2022 Birth): Log-Mel Spectrogram & Seq2Seq Transformer", "notes": "680k-hour multilingual speech recognition Transformer: audio STFT, encoder-decoder, and beam search.", "repo_label": "openai/whisper", "start_files": ["whisper/model.py", "whisper/audio.py", "whisper/decoding.py", "whisper/transcribe.py"]},
    {"tag": "whisper-latest", "era": "OpenAI Whisper 2 (Modern): Large-v3 & Word-Level DTW Timestamp Alignment", "notes": "Modern Whisper ASR with Dynamic Time Warping cross-attention timestamp alignment and VAD.", "repo_label": "openai/whisper", "start_files": ["whisper/model.py", "whisper/decoding.py", "whisper/timing.py"]},
    {"tag": "piper-latest", "era": "Piper TTS (Modern Edge): Fast C++ ONNXRuntime VITS Neural Speech Synthesis", "notes": "Ultra-fast local neural Text-to-Speech using VITS end-to-end variational waveform generation.", "repo_label": "rhasspy/piper", "start_files": ["src/cpp/piper.cpp", "src/cpp/main.cpp"]},
    {"tag": "coqui-tts-0.10", "era": "Coqui TTS 1 (2022): Multi-Speaker VITS, Tacotron2 & HiFi-GAN Vocoder", "notes": "Open-source deep-learning TTS toolkit uniting duration predictors, normalizing flows, and vocoders.", "repo_label": "coqui-ai/TTS", "start_files": ["TTS/tts/models/vits.py", "TTS/vocoder/models/hifigan_generator.py"]},
    {"tag": "coqui-tts-latest", "era": "Coqui XTTS (Modern): Zero-Shot Voice Cloning GPT-Audio Codec Architecture", "notes": "Autoregressive GPT-2 acoustic token generator + HiFi-GAN decoder for 3-second voice cloning.", "repo_label": "coqui-ai/TTS", "start_files": ["TTS/tts/models/xtts.py", "TTS/tts/models/vits.py"]},
    {"tag": "kaldi-2018", "era": "Kaldi ASR 1 (Hidden Gem): C++ WFST Lattice Decoder & MFCC Feature Pipeline", "notes": "Foundational C++ speech recognition toolkit: Weighted Finite-State Transducer (WFST) beam decoder.", "repo_label": "kaldi-asr/kaldi", "start_files": ["src/decoder/lattice-faster-decoder.cc", "src/feat/feature-mfcc.cc"]},
    {"tag": "kaldi-latest", "era": "Kaldi ASR 2 (Modern): Production C++ WFST Decoder, Acoustic Models & Aligners", "notes": "Modern Kaldi C++ speech decoding graph engine powering WhisperX/MFA forced aligners worldwide.", "repo_label": "kaldi-asr/kaldi", "start_files": ["src/decoder/lattice-faster-decoder.cc", "src/feat/feature-mfcc.cc"]},
]
MACHINE_HOTSPOTS = [
    ("orbslam3-2021", "src/Tracking.cc", "Visual-Inertial ORB feature tracking, pose estimation & keyframe insertion"),
    ("cartographer-latest", "cartographer/mapping/internal/2d/pose_graph_2d.cc", "Sparse pose-graph SLAM optimization & loop-closure constraint builder"),
    ("sqlite-latest", "src/btree.c", "Pure C B-Tree & B+Tree page splitter, cursor rebalancing & freelist manager"),
    ("mysql-latest", "storage/innobase/btr/btr0cur.cc", "InnoDB clustered B+Tree cursor search, pessimistic page split & latch manager"),
    ("postgres-latest", "src/backend/access/nbtree/nbtinsert.c", "Lehman-Yao concurrent B-Tree insertion, suffix pivot truncation & deduplication"),
    ("lmdb-latest", "libraries/liblmdb/mdb.c", "Single-file zero-copy mmap() copy-on-write B+Tree with lock-free MVCC readers"),
    ("scrapy-latest", "scrapy/core/engine.py", "Asynchronous Twisted/asyncio web crawler execution loop & frontier scheduler"),
    ("haproxy-latest", "src/lb_chash.c", "Consistent-hashing backend server ring & dynamic weight load balancer"),
    ("envoy-latest", "source/common/upstream/maglev_lb.cc", "Google Maglev minimal-disruption consistent-hash lookup table builder"),
    ("whisper-latest", "whisper/model.py", "Audio Log-Mel encoder-decoder Transformer with cross-attention alignment"),
]

VERSIONS = [v["tag"] for v in VERSION_META]
VALID_EXTS = (".c", ".cc", ".cpp", ".cu", ".cuh", ".h", ".hpp", ".py", ".java")
SKIP_DIRS = {".git", "test", "tests", "doc", "docs", "third_party", "benchmark", "testing"}

IGNORE_WORDS = {
    "if", "else", "elif", "for", "while", "do", "switch", "case", "default", "break",
    "continue", "return", "goto", "sizeof", "typedef", "struct", "union", "enum",
    "class", "namespace", "template", "typename", "using", "public", "private",
    "protected", "virtual", "override", "final", "static", "extern", "const",
    "constexpr", "volatile", "inline", "void", "char", "short", "int", "long",
    "float", "double", "bool", "auto", "signed", "unsigned", "NULL", "nullptr",
    "true", "false", "uint8_t", "uint16_t", "uint32_t", "uint64_t", "int32_t",
    "int64_t", "size_t", "def", "import", "from", "as", "pass", "None", "True",
    "False", "self", "cls", "std", "torch", "nn", "np", "this", "new", "package"
}

CORE_PRIMITIVES = {
    "Tracking", "LocalMapping", "LoopClosing", "PoseGraph2D", "BtCursor", "Btree",
    "Vdbe", "btr_cur_t", "buf_pool_t", "DBImpl", "CompactionJob", "BTPageOpaque",
    "MDB_txn", "ExecutionEngine", "Scheduler", "Generator", "FetcherThread",
    "proxy", "server", "MaglevLoadBalancer", "Whisper", "AudioEncoder", "VitsModel"
}

ARCH_IFDEF_RE = re.compile(r"^\s*#\s*(?:if|ifdef|elif)\b.*(?:__CUDACC__|__AVX2__|__AVX512F__|__ARM_NEON|USE_CUDA|USE_EPOLL|HAVE_MMAP)")

BROAD_DEF_RE = re.compile(
    r"^\s*(?:"
    r"#\s*define\s+([a-zA-Z_]\w{2,})"
    r"|(?:public|private|protected|export|default|abstract|final|override|static|async|virtual|inline|extern|\s)*"
    r"(?:def|class|struct|enum|union|trait|interface|type)\s+([a-zA-Z_]\w{2,})"
    r"|(?:public|private|protected|override|static|async|\s)*([a-zA-Z_]\w{2,})\s*\([^;{}]*\)\s*(?::\s*[\w<>\[\],\s|?]+)?\s*\{?\s*$"
    r")"
)

ANY_IMPORT_RE = re.compile(
    r"""^\s*(?:#\s*include\s*[<"]([^>"]+)[>"]|(?:from|import)\s+([a-zA-Z0-9_./@-]+))"""
)
def scan_dir(base_dir: pathlib.Path):
    files = {}
    if not base_dir.exists():
        return files
    for root, dirs, filenames in os.walk(base_dir):
        dirs[:] = [d for d in dirs if d not in SKIP_DIRS]
        for fname in filenames:
            if fname.endswith(VALID_EXTS) and not fname.startswith("test_"):
                full_path = pathlib.Path(root) / fname
                rel_path = full_path.relative_to(base_dir).as_posix()
                files[rel_path] = full_path.read_text(encoding="utf-8", errors="replace")
    return files


def index_version(files: dict):
    defs = defaultdict(list)
    tooltips = {}
    for path, text in files.items():
        for idx, line in enumerate(text.splitlines(), 1):
            stripped = line.lstrip()
            if not stripped or stripped.startswith(("//", "/*", "*", "if", "for", "while", "switch", "catch", "return")):
                continue
            m = BROAD_DEF_RE.match(line)
            if m:
                sym = next((g for g in m.groups() if g), None)
                if sym and sym not in IGNORE_WORDS and len(sym) >= 3:
                    defs[sym].append([path, idx])
                    tooltips.setdefault(sym, stripped[:120])

    known = set(defs.keys())
    def_locs = {tuple(loc) for locs in defs.values() for loc in locs}
    refs = defaultdict(list)

    for path, text in files.items():
        for idx, line in enumerate(text.splitlines(), 1):
            code_part = line.split("//")[0].split("#")[0]
            for m in re.finditer(r"\b([a-zA-Z_]\w{2,})\b", code_part):
                w = m.group(1)
                if w in known and len(refs[w]) < 600 and (path, idx) not in def_locs:
                    refs[w].append([path, idx])

    xref = {sym: {"defs": defs[sym][:60], "refs": refs[sym]} for sym in known}
    return xref, tooltips


def compute_added_lines(prev_text: str | None, cur_text: str) -> set:
    if not prev_text:
        return set()
    added = set()
    matcher = difflib.SequenceMatcher(None, prev_text.splitlines(), cur_text.splitlines(), autojunk=False)
    for tag, _, _, j1, j2 in matcher.get_opcodes():
        if tag in ("insert", "replace"):
            added.update(range(j1 + 1, j2 + 1))
    return added
HTML_TEMPLATE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>{tag} — {path}</title>
<style>
  body {{ margin: 0; font-family: ui-monospace, SFMono-Regular, Menlo, monospace; background: #0d1117; color: #c9d1d9; display: flex; flex-direction: column; height: 100vh; }}
  header {{ background: #161b22; padding: 10px 16px; border-bottom: 1px solid #30363d; display: flex; flex-wrap: wrap; gap: 10px; align-items: center; }}
  select, button, input {{ background: #21262d; color: #c9d1d9; border: 1px solid #30363d; border-radius: 6px; padding: 4px 10px; cursor: pointer; }}
  .pills {{ display: flex; flex-wrap: wrap; gap: 6px; padding: 6px 16px; background: #161b22; border-bottom: 1px solid #30363d; }}
  .pill {{ background: #1f6feb22; color: #58a6ff; padding: 2px 8px; border-radius: 12px; font-size: 12px; text-decoration: none; }}
  .workspace {{ display: flex; flex: 1; overflow: hidden; }}
  .code-pane {{ flex: 1; overflow: auto; padding: 12px 0; }}
  .line {{ display: flex; padding: 0 16px; line-height: 1.45; font-size: 13px; white-space: pre; }}
  .line:target {{ background: #bb800933; }}
  .line.added {{ border-left: 3px solid #3fb950; background: #2ea04315; }}
  .line.arch-hw {{ border-left: 3px solid #d29922; background: #d2992218; }}
  .lno {{ width: 52px; color: #6e7681; text-decoration: none; user-select: none; flex-shrink: 0; }}
  .sym {{ color: #79c0ff; cursor: pointer; }}
  .sym:hover {{ text-decoration: underline; }}
  .ipc {{ color: #ff7b72; font-weight: bold; cursor: pointer; }}
  .inc {{ color: #a5d6ff; text-decoration: underline; }}
  #xref-modal {{ display: none; position: fixed; bottom: 16px; right: 24px; width: 460px; max-height: 55vh; overflow: auto; background: #161b22; border: 1px solid #58a6ff; border-radius: 8px; padding: 12px; z-index: 50; box-shadow: 0 8px 24px #000000aa; }}
  #notes-drawer {{ width: 360px; background: #161b22; border-left: 1px solid #30363d; padding: 12px; display: none; flex-direction: column; gap: 8px; overflow-y: auto; }}
  textarea {{ flex: 1; min-height: 140px; background: #0d1117; color: #c9d1d9; border: 1px solid #30363d; border-radius: 6px; padding: 8px; font-family: sans-serif; }}
  .drop-zone {{ border: 1px dashed #58a6ff; border-radius: 6px; padding: 10px; text-align: center; font-size: 12px; color: #8b949e; }}
</style>
</head>
<body>
<header><a href="{root_rel}index.html" style="color:#58a6ff;text-decoration:none;font-weight:bold;">Robotics/SLAM, DB B+Trees, Crawlers, Load Balancers &amp; Audio/TTS Mega-Explorer</a>
  <select onchange="switchVersion(this.value)">{version_options}</select>
  <span>{path}</span>
  <button onclick="toggleNotes()">Notes &amp; Multi-PDF Vault</button>
</header>
<div class="pills">{pills_html}</div>
<div class="workspace">
  <div class="code-pane">{code_html}</div>
  <aside id="notes-drawer">
    <strong>Dual-Key Encrypted Notes &amp; Multi-PDF Vault</strong>
    <small style="color:#8b949e;">Default / Master Recovery Key: <code>GATE_CS_MASTER_2026</code></small>
    <input type="password" id="note-pass" value="GATE_CS_MASTER_2026" placeholder="Password (or Master Recovery Key)">
    <select id="note-scope">
      <option value="file:{path}">File: {path}</option>
      <option value="mod:{module_dir}">Module: {module_dir}/</option>
    </select>
    <textarea id="note-text" placeholder="Write ORB-SLAM, InnoDB B+Tree, SQLite VDBE, Scrapy/Nutch, HAProxy/Envoy, or Whisper/TTS notes..."></textarea>
    <div class="drop-zone">
      Add / Append PDFs or Diagrams:
      <input type="file" id="note-file" accept=".pdf,image/*" multiple style="margin-top:6px;width:100%;">
    </div>
    <div style="display:flex;gap:6px;">
      <button onclick="saveVault(false)" style="border-color:#3fb950;color:#3fb950;">Save / Append PDFs</button>
      <button onclick="loadVault()">Load / Decrypt</button>
    </div>
    <div id="attachments-list"></div>
  </aside>
</div>
<div id="xref-modal"></div>
<script src="{root_rel}{tag}/xref_index.js"></script>
<script>
const ROOT_REL = "{root_rel}";
const CUR_TAG = "{tag}";
const CUR_PATH = "{path}";
const MASTER_KEY = "GATE_CS_MASTER_2026";
let currentVaultState = {{ text: "", attachments: [] }};

function switchVersion(newTag) {{
  window.location.href = ROOT_REL + newTag + "/" + CUR_PATH + ".html";
}}

function showXref(sym) {{
  const data = window.XREF_INDEX && window.XREF_INDEX[sym];
  if (!data) return;
  const box = document.getElementById("xref-modal");
  let html = `<div style="display:flex;justify-content:space-between;"><strong>${{sym}}</strong><button onclick="this.parentElement.parentElement.style.display='none'">✕</button></div>`;
  html += `<div style="color:#3fb950;margin-top:6px;">Definitions (${{data.defs.length}})</div>`;
  data.defs.forEach(([f, l]) => {{
    html += `<div><a style="color:#58a6ff" href="${{ROOT_REL}}${{CUR_TAG}}/${{f}}.html#L${{l}}">${{f}}:${{l}}</a></div>`;
  }});
  html += `<div style="color:#d29922;margin-top:6px;">References (${{data.refs.length}})</div>`;
  data.refs.forEach(([f, l]) => {{
    html += `<div><a style="color:#c9d1d9" href="${{ROOT_REL}}${{CUR_TAG}}/${{f}}.html#L${{l}}">${{f}}:${{l}}</a></div>`;
  }});
  box.innerHTML = html;
  box.style.display = "block";
}}

function toggleNotes() {{
  const d = document.getElementById("notes-drawer");
  d.style.display = d.style.display === "none" ? "flex" : "none";
}}

function openDB() {{
  return new Promise((res, rej) => {{
    const req = indexedDB.open("SlamDbBtreeCrawlerLbAudioVault", 1);
    req.onupgradeneeded = () => req.result.createObjectStore("notes");
    req.onsuccess = () => res(req.result);
    req.onerror = () => rej(req.error);
  }});
}}

async function deriveKey(password, salt) {{
  const enc = new TextEncoder();
  const baseKey = await crypto.subtle.importKey("raw", enc.encode(password), "PBKDF2", false, ["deriveKey"]);
  return crypto.subtle.deriveKey(
    {{ name: "PBKDF2", salt, iterations: 100000, hash: "SHA-256" }},
    baseKey,
    {{ name: "AES-GCM", length: 256 }},
    false,
    ["encrypt", "decrypt"]
  );
}}
async function encryptWithPass(password, plainBytes) {{
  const salt = crypto.getRandomValues(new Uint8Array(16));
  const iv = crypto.getRandomValues(new Uint8Array(12));
  const key = await deriveKey(password, salt);
  const cipher = await crypto.subtle.encrypt({{ name: "AES-GCM", iv }}, key, plainBytes);
  return {{ salt: Array.from(salt), iv: Array.from(iv), cipher: Array.from(new Uint8Array(cipher)) }};
}}

async function decryptWithPass(password, slot) {{
  const key = await deriveKey(password, new Uint8Array(slot.salt));
  return crypto.subtle.decrypt({{ name: "AES-GCM", iv: new Uint8Array(slot.iv) }}, key, new Uint8Array(slot.cipher));
}}

function renderAttachments() {{
  const list = document.getElementById("attachments-list");
  list.innerHTML = "";
  currentVaultState.attachments.forEach((att, idx) => {{
    const blob = new Blob([new Uint8Array(att.bytes)], {{ type: att.type || "application/pdf" }});
    const url = URL.createObjectURL(blob);
    list.innerHTML += `<div style="display:flex;justify-content:space-between;align-items:center;margin-top:6px;background:#0d1117;padding:4px 8px;border-radius:4px;border:1px solid #30363d;">` +
      `<a style="color:#58a6ff;font-size:12px;overflow:hidden;text-overflow:ellipsis;" href="${{url}}" download="${{att.name}}" target="_blank">${{att.name}}</a>` +
      `<button style="padding:1px 6px;color:#ff7b72;font-size:11px;" onclick="removeAttachment(${{idx}})">✕</button></div>`;
  }});
}}

async function removeAttachment(idx) {{
  currentVaultState.attachments.splice(idx, 1);
  renderAttachments();
  await saveVault(true);
}}

async function saveVault(skipFileInput = false) {{
  const pass = document.getElementById("note-pass").value.trim() || MASTER_KEY;
  const scope = document.getElementById("note-scope").value;
  currentVaultState.text = document.getElementById("note-text").value;

  if (!skipFileInput) {{
    const fileInput = document.getElementById("note-file");
    for (const f of fileInput.files) {{
      const buf = await f.arrayBuffer();
      currentVaultState.attachments.push({{ name: f.name, type: f.type, addedAt: new Date().toISOString(), bytes: Array.from(new Uint8Array(buf)) }});
    }}
    fileInput.value = "";
  }}

  const plainBytes = new TextEncoder().encode(JSON.stringify(currentVaultState));
  const userSlot = await encryptWithPass(pass, plainBytes);
  const masterSlot = await encryptWithPass(MASTER_KEY, plainBytes);
  const db = await openDB();
  const tx = db.transaction("notes", "readwrite");
  tx.objectStore("notes").put({{ userSlot, masterSlot, savedAt: new Date().toISOString() }}, scope);
  renderAttachments();
  alert("Encrypted & saved locally (recoverable via your password OR Master Key)!");
}}
async function loadVault() {{
  const pass = document.getElementById("note-pass").value.trim() || MASTER_KEY;
  const scope = document.getElementById("note-scope").value;
  const db = await openDB();
  const tx = db.transaction("notes", "readonly");
  const req = tx.objectStore("notes").get(scope);
  req.onsuccess = async () => {{
    if (!req.result) {{
      currentVaultState = {{ text: "", attachments: [] }};
      renderAttachments();
      return alert("No saved notes or PDFs for this scope yet.");
    }}
    try {{
      let plain;
      if (req.result.userSlot) {{
        try {{
          plain = await decryptWithPass(pass, req.result.userSlot);
        }} catch (_) {{
          plain = await decryptWithPass(pass, req.result.masterSlot);
        }}
      }} else {{
        plain = await decryptWithPass(pass, req.result);
      }}
      currentVaultState = JSON.parse(new TextDecoder().decode(plain));
      document.getElementById("note-text").value = currentVaultState.text || "";
      renderAttachments();
    }} catch (e) {{
      alert("Wrong password. Tip: enter Master Recovery Key GATE_CS_MASTER_2026.");
    }}
  }};
}}
</script>
</body>
</html>
"""


def main():
    repos_root = pathlib.Path(sys.argv[1])
    out_dir = pathlib.Path(sys.argv[2])
    out_dir.mkdir(parents=True, exist_ok=True)

    version_files = {}
    for v in VERSION_META:
        tag = v["tag"]
        print(f"Scanning {tag}...")
        version_files[tag] = scan_dir(repos_root / tag)

    total_written_bytes = 0
    prev_files = {}
    prev_family = None
    for v in VERSION_META:
        tag = v["tag"]
        family = tag.split("-")[0]
        files = version_files[tag]
        if not files:
            continue
        if total_written_bytes >= MAX_SITE_BYTES:
            print(f"Reached {total_written_bytes / (1024*1024):.1f} MB safety cap; skipping remaining milestones.")
            version_files[tag] = {}
            continue

        print(f"Indexing & rendering {tag} ({len(files)} files)...")
        all_paths = set(files.keys())
        xref, tooltips = index_version(files)
        known = set(xref.keys())

        tag_dir = out_dir / tag
        tag_dir.mkdir(parents=True, exist_ok=True)
        xref_bytes = ("window.XREF_INDEX = " + json.dumps(xref) + ";").encode("utf-8")
        (tag_dir / "xref_index.js").write_bytes(xref_bytes)
        total_written_bytes += len(xref_bytes)

        rendered_count = 0
        for path, text in files.items():
            if total_written_bytes >= MAX_SITE_BYTES:
                break
            prev_text = prev_files.get(path) if family == prev_family else None
            added_lines = compute_added_lines(prev_text if prev_text != text else None, text)

            depth = len(pathlib.PurePosixPath(path).parts)
            root_rel = "../" * depth
            pills = []
            code_rows = []

            for idx, raw_line in enumerate(text.splitlines(), 1):
                m_def = BROAD_DEF_RE.match(raw_line)
                if m_def and len(pills) < 14:
                    sym_p = next((g for g in m_def.groups() if g), None)
                    if sym_p and sym_p not in IGNORE_WORDS:
                        pills.append(f'<a class="pill" href="#L{idx}">{html.escape(sym_p)}</a>')

                esc = html.escape(raw_line)
                imp_m = ANY_IMPORT_RE.match(raw_line)
                linked_import = False
                if imp_m:
                    raw_mod = imp_m.group(1) or imp_m.group(2)
                    mod_as_path = raw_mod.replace(".", "/")
                    target = next(
                        (cand for cand in all_paths if cand == raw_mod or cand.endswith(f"/{raw_mod}") or any(cand.endswith(f"/{mod_as_path}{ext}") for ext in VALID_EXTS)),
                        None
                    )
                    if target:
                        rel_href = os.path.relpath(f"{tag}/{target}.html", f"{tag}/{pathlib.PurePosixPath(path).parent}").replace("\\", "/")
                        esc_mod = html.escape(raw_mod)
                        rendered_line = esc.replace(esc_mod, f'<a class="inc" href="{rel_href}">{esc_mod}</a>', 1)
                        linked_import = True
                if not linked_import:
                    def repl(m):
                        w = m.group(1)
                        if w in CORE_PRIMITIVES:
                            return f'<span class="ipc" onclick="showXref(\'{w}\')">{w}</span>'
                        if w in known:
                            tip = html.escape(tooltips.get(w, ""), quote=True)
                            return f'<span class="sym" title="{tip}" onclick="showXref(\'{w}\')">{w}</span>'
                        return w
                    rendered_line = re.sub(r"\b([a-zA-Z_]\w{2,})\b", repl, esc)

                if ARCH_IFDEF_RE.match(raw_line):
                    cls = "line arch-hw"
                elif idx in added_lines:
                    cls = "line added"
                else:
                    cls = "line"
                code_rows.append(f'<div class="{cls}" id="L{idx}"><a class="lno" href="#L{idx}">{idx}</a><span>{rendered_line}</span></div>')

            ver_opts = "".join(f'<option value="{ver}" {"selected" if ver == tag else ""}>{ver}</option>' for ver in VERSIONS if version_files.get(ver))
            mod_dir = str(pathlib.PurePosixPath(path).parent)
            out_file = tag_dir / f"{path}.html"
            out_file.parent.mkdir(parents=True, exist_ok=True)
            html_bytes = HTML_TEMPLATE.format(
                tag=tag, path=path, root_rel=root_rel, version_options=ver_opts,
                pills_html="".join(pills), code_html="\n".join(code_rows), module_dir=mod_dir
            ).encode("utf-8")
            out_file.write_bytes(html_bytes)
            total_written_bytes += len(html_bytes)
            rendered_count += 1

        prev_files = files
        prev_family = family
        quick_links = "".join(
            f'<li><a href="{sf}.html" style="color:#58a6ff;">{sf}</a></li>'
            for sf in v["start_files"] if sf in all_paths
        )
        file_list = "".join(f'<li><a href="{p}.html" style="color:#c9d1d9;">{p}</a></li>' for p in sorted(files)[:rendered_count])
        (out_dir / tag / "index.html").write_text(
            f'<body style="background:#0d1117;color:#c9d1d9;font-family:monospace;padding:20px;">'
            f'<p><a href="../index.html" style="color:#58a6ff;">&larr; All Robotics/SLAM, DB B+Trees, Crawlers, Load Balancers &amp; Audio/TTS Milestones</a></p>'
            f'<h2>{tag} — {v["era"]}</h2>'
            f'<p style="color:#8b949e;">{v["notes"]}</p>'
            f'<h3 style="color:#3fb950;">Start Here</h3><ul>{quick_links}</ul>'
            f'<h3>All Indexed Files ({rendered_count})</h3><ul>{file_list}</ul></body>',
            encoding="utf-8"
        )

    print(f"Total site size generated: {total_written_bytes / (1024*1024):.1f} MB")

    rows = []
    for v in VERSION_META:
        tag = v["tag"]
        count = len(version_files[tag])
        if not count:
            continue
        start_html = "<br>".join(
            f'<a href="{tag}/{sf}.html" style="color:#79c0ff;font-size:12px;">{pathlib.PurePosixPath(sf).name}</a>'
            for sf in v["start_files"] if sf in version_files[tag]
        )
        rows.append(
            f'<tr style="border-bottom:1px solid #30363d;">'
            f'<td style="padding:12px;"><a href="{tag}/index.html" style="color:#58a6ff;font-weight:bold;">{tag}</a></td>'
            f'<td style="padding:12px;color:#3fb950;">{v["era"]}</td>'
            f'<td style="padding:12px;">{v["repo_label"]}</td>'
            f'<td style="padding:12px;">{count} files</td>'
            f'<td style="padding:12px;">{start_html}</td>'
            f'<td style="padding:12px;color:#8b949e;font-family:sans-serif;">{v["notes"]}</td>'
            f'</tr>'
        )

    hw_rows = "".join(
        f'<tr style="border-bottom:1px solid #30363d;">'
        f'<td style="padding:10px;"><a href="{htag}/{hp}.html" style="color:#ff7b72;">{htag}/{hp}</a></td>'
        f'<td style="padding:10px;color:#d29922;">{desc}</td>'
        f'</tr>'
        for htag, hp, desc in MACHINE_HOTSPOTS if hp in version_files.get(htag, {})
    )

    front_html = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Robotics/SLAM, DB Storage Engines &amp; B+Trees, Crawlers, Load Balancers &amp; Audio/TTS Mega-Explorer (44 Milestones)</title>
<style>
  body {{ background: #0d1117; color: #c9d1d9; font-family: ui-monospace, SFMono-Regular, Menlo, monospace; padding: 32px; max-width: 1260px; margin: auto; }}
  h1, h2 {{ color: #f0f6fc; }}
  table {{ width: 100%; border-collapse: collapse; margin-top: 16px; background: #161b22; border: 1px solid #30363d; border-radius: 8px; overflow: hidden; }}
  th {{ text-align: left; padding: 12px; background: #21262d; color: #f0f6fc; border-bottom: 1px solid #30363d; }}
</style>
</head>
<body>
  <h1>Robotics/SLAM, DB Storage Engines &amp; B+Trees, Crawlers, Load Balancers &amp; Audio/TTS Mega-Explorer (44 Milestones)</h1>
  <p style="color:#8b949e;font-family:sans-serif;line-height:1.6;">
    Traces 44 architectural milestones across <strong>ORB-SLAM2/3, Cartographer &amp; ROS 2</strong>, <strong>SQLite VDBE/B-Tree, MySQL InnoDB B+Tree, RocksDB, PostgreSQL nbtree &amp; LMDB</strong>, <strong>Scrapy &amp; Apache Nutch Crawlers</strong>, <strong>HAProxy, Envoy &amp; NGINX Load Balancers</strong>, and <strong>Whisper, Piper VITS, Coqui XTTS &amp; Kaldi WFST</strong>.
  </p>
  <table>
    <thead>
      <tr>
        <th>Milestone</th>
        <th>Architectural Era</th>
        <th>Repository</th>
        <th>Indexed Files</th>
        <th>Start Here</th>
        <th>Key Breakthroughs</th>
      </tr>
    </thead>
    <tbody>{"".join(rows)}</tbody>
  </table>

  <h2 style="margin-top:32px;color:#ff7b72;">SLAM Pose-Graph, Clustered B+Tree Splits, URL Frontier, Maglev Hash &amp; Audio/TTS Hotspots</h2>
  <table>
    <thead>
      <tr><th>Engine / Hardware Boundary File</th><th>Architectural Role</th></tr>
    </thead>
    <tbody>{hw_rows}</tbody>
  </table>
</body>
</html>"""
    (out_dir / "index.html").write_text(front_html, encoding="utf-8")


if __name__ == "__main__":
    main()
