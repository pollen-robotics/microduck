# LLM / VLM as a slow, high-level "brain" for a pet robot (state as of December 2026)

Reading guide: "measured" means a number from a paper, an official benchmark file or a described test rig. "Marketing" means a vendor claim with no independent check. Anything under "Inferences" is my reasoning, not a sourced fact.

## 1. Generative Agents (Park et al., 2023): architecture, emergent behaviour, critiques and follow-ups

### Takeaway
The memory stream + reflection + planning loop is the reference design for a slow layer that reads a log and writes higher-level conclusions, and its ablations show each part measurably adds believability. Its published weaknesses are exactly the ones a pet would suffer from: high cost, over-polite and over-cooperative characters, embellished memories, and a finite repertoire once the environment stops changing.

### Cited Findings
- Venue: UIST 2023. Three components: a memory stream (natural-language log of experiences), reflection (synthesis into higher-level inferences), planning (turning those into action plans). — [arXiv 2304.03442](https://arxiv.org/abs/2304.03442)
- Retrieval score = recency + importance + relevance, each min-max normalised, all weights 1. Recency decays exponentially at 0.995 per sandbox hour since last retrieval; importance is an LLM-assigned integer 1-10 at write time; relevance is embedding cosine similarity to the query. — [ar5iv full text](https://ar5iv.labs.arxiv.org/html/2304.03442)
- Reflection is triggered when the summed importance of recent events exceeds 150; in practice roughly two to three times per simulated day. The model is shown the 100 most recent memories, asked for salient questions, retrieves for each, then writes insights that cite the supporting memory records. — [ar5iv full text](https://ar5iv.labs.arxiv.org/html/2304.03442)
- Planning is top-down: a 5-8 chunk day plan, recursively decomposed to hour-long then 5-15 minute actions; plans live in the memory stream and are re-planned from the point of an interruption. — [ar5iv full text](https://ar5iv.labs.arxiv.org/html/2304.03442)
- Measured emergent behaviour over two simulated days with 25 agents: knowledge of a mayoral candidacy spread from 1 agent (4%) to 8 (32%); knowledge of a Valentine's party from 1 (4%) to 13 (52%); relationship network density rose from 0.167 to 0.74; 5 of 12 invited agents turned up at the party. — [ar5iv full text](https://ar5iv.labs.arxiv.org/html/2304.03442)
- Measured believability (100 human raters, TrueSkill): full architecture 29.89; no reflection 26.88; no reflection or planning 25.64; human crowdworker role-play 22.95; no memory/planning/reflection 21.21. Differences significant (Kruskal-Wallis H(4)=150.29, p<0.001) except crowdworker vs fully ablated. — [ar5iv full text](https://ar5iv.labs.arxiv.org/html/2304.03442)
- Failure modes the authors document: retrieval misses (agent heard news but denies knowing it); embellishment (inventing details never observed; importing world knowledge about a same-named famous person); 6 of 453 (1.3%) answers about who knows whom were hallucinated; dialogue "overly formal"; over-cooperation (an agent rarely declined suggestions and her interests drifted to match others); spatial/norm errors (lunch at a bar, several agents in a one-person bathroom, entering closed shops). — [ar5iv full text](https://ar5iv.labs.arxiv.org/html/2304.03442)
- Cost: model was gpt-3.5-turbo; 25 agents for two days cost "thousands of dollars" in token credits and took multiple real days. — [ar5iv full text](https://ar5iv.labs.arxiv.org/html/2304.03442)
- Cost-reduced variant, "Affordable Generative Agents" (Yu et al., arXiv preprint 2024, no named peer-reviewed venue): a "Lifestyle Policy" stores decomposed plans and reuses them without an LLM call when a new plan's embedding has cosine similarity >= 0.97 to a stored one and the environment precondition holds; "Social Memory" compresses ~2,000 tokens of conversational context into ~100. Measured token use: 31.1% of baseline in a 3-agent town (1.417M vs 4.548M tokens per two game days), 42.7% in the 25-agent town (10.86M vs 25.41M), and 3.4% of baseline in VirtualHome. — [arXiv 2402.02053v2](https://arxiv.org/html/2402.02053v2)
- Same paper, on the limits of emergence: the cumulative number of distinct activity types per agent plateaus over repeated runs; the authors conclude agents "can only generate finite behaviors in fixed environments". Injecting random memories ("mind wandering") did not change cost. — [arXiv 2402.02053v2](https://arxiv.org/html/2402.02053v2); [abstract](https://arxiv.org/abs/2402.02053)
- 1,000-person follow-up (Park et al., arXiv November 2024): agents built from two-hour interview transcripts of 1,052 real people reproduce each person's General Social Survey answers 85% as accurately as the person reproduces their own answers two weeks later. This is a normalised score against human test-retest consistency, not raw accuracy. Interview-based agents also reduced accuracy gaps across racial and ideological groups relative to demographic-description agents. — [arXiv 2411.10109](https://arxiv.org/abs/2411.10109); [Stanford HAI brief](https://hai.stanford.edu/policy/simulating-human-behavior-with-ai-agents)
- A 2026 survey of agent memory names a specific long-run hazard: an incorrect reflection, once stored, keeps influencing later decisions; it recommends "reflection grounding", i.e. requiring each reflection to cite the episodic evidence it rests on. — [arXiv 2603.07670](https://arxiv.org/pdf/2603.07670)

### Inferences
- The 1,000-person result shows the value of the architecture comes from rich, specific grounding data (an interview) rather than from the LLM's priors. The pet analogue is that the slow layer should be fed the duck's own event log and its own fixed character sheet, and should not be asked to imagine what a duck would do.
- The Lifestyle Policy is effectively "compile LLM decisions into a cached routine and stop calling the LLM". That is the same shape as the duck idea of a slow layer composing routines that then run locally; the paper's 31-43% cost figure is an upper bound on what remains once caching saturates, since savings grow with repetition.
- The plateau finding is a warning: with a fixed skill set and a fixed home, an LLM planner alone will not produce open-ended novelty. Novelty has to come from the world (new people, objects, schedules) or from adding skills.
- Over-cooperation and formal speech are symptoms of the assistant persona leaking through. For a non-speaking animal this would show up as a pet that is always agreeable, always approaches, never sulks or ignores.

### Gaps
- The original paper gives no per-call or per-agent-day dollar figure, only "thousands of dollars"; modern prices make the absolute number obsolete.
- No peer-reviewed venue could be confirmed for Affordable Generative Agents.
- I did not find a study running the Generative Agents architecture on a physical robot for days or weeks.

## 2. LLM-driven robots and robot characters

### Takeaway
The robust pattern across SayCan, Code as Policies, Voyager, GenEM and LLM-to-behaviour-tree work is the same: the model picks or composes from a fixed, named skill vocabulary, and something outside the model (affordance scores, a verifier, a parser, a human) checks the result. For expressive, non-verbal behaviour the best evidence is GenEM, where composed behaviours were rated comparably to a professional animator's on a wheeled robot in video studies. Consumer AI pets split into cloud-LLM talkers (Loona) and local, non-LLM emotion models (Moflin); the flagship LLM home robot (Ballie) never shipped.

### Cited Findings
Planning and code generation over a skill vocabulary
- SayCan (Ahn et al., CoRL 2022): the LLM scores candidate skills by usefulness, learned value functions score them by feasibility in the current state, and the product selects the next skill. Measured on 101 real-kitchen instructions: 84% plan success, 74% execution success; grounding with affordances roughly halved errors versus the LLM alone. — [say-can.github.io](https://say-can.github.io); [arXiv 2204.01691](https://arxiv.org/pdf/2204.01691.pdf); [Google Research blog](https://research.google/blog/towards-helpful-robots-grounding-language-in-robotic-affordances/)
- Code as Policies (Liang et al., arXiv 2022): the LLM writes Python "language model programs" that call perception and control primitives; Google reports better generalisation than emitting natural-language action lists. — [arXiv 2209.07753](https://ar5iv.labs.arxiv.org/html/2209.07753); [Google Research blog](https://research.google/blog/robots-that-write-their-own-code/)
- Voyager (Wang et al., arXiv 2023, Minecraft, GPT-4): automatic curriculum + a growing library of executable code skills indexed by embedding + iterative prompting with self-verification. Measured: 3.3x more unique items, 2.3x longer distances, tech-tree milestones up to 15.3x faster than prior methods. Ablations: removing self-verification cuts discovered items by 73%; a random curriculum cuts them by 93%; without the skill library progress plateaus; GPT-4 found 5.7x more unique items than GPT-3.5 for code generation. — [arXiv 2305.16291](https://arxiv.org/abs/2305.16291); [full text](https://arxiv.org/html/2305.16291v2)
- Eureka (Ma et al., ICLR 2024): GPT-4 writes reward-function code from environment source, refined by evolutionary search with training feedback. Measured across 29 simulated RL environments and 10 robot morphologies: beats expert human rewards on 83% of tasks, 52% average normalised improvement. — [arXiv 2310.12931](https://arxiv.org/abs/2310.12931); [ICLR 2024 poster](https://iclr.cc/virtual/2024/poster/18971)
- LLM-generated behaviour trees: one-step BT generation reached 70.58% success on 17 assembly tasks, with failures attributed to logically incoherent trees; human-in-the-loop generation gave the best success/efficiency balance; fine-tuning small models mainly improved executability, not task success. — [arXiv 2409.09435](https://arxiv.org/html/2409.09435v1); [LLM-as-BT-Planner, arXiv 2409.10444](https://arxiv.org/html/2409.10444v2)
- BTGenBot-2 (Izzo et al., arXiv 2026): a 1B-parameter open model emitting XML behaviour trees, self-reported 90.38% zero-shot and 98.07% one-shot success on the authors' own benchmark; the authors note the field lacks a standard benchmark. — [arXiv 2602.01870](https://arxiv.org/pdf/2602.01870)

Expressive and non-verbal behaviour
- GenEM (Mahadevan et al., HRI 2024, Google DeepMind): pipeline of (1) reason about social norms and how a human would express the behaviour, (2) translate to a robot procedure given a text description of the robot's capabilities, (3) generate parametrised code from a skill library, (4) optionally revise from human feedback. GPT-4 (gpt-4-0613), temperature 0. Robot: mobile base, pan/tilt head, light strip, speech/sound module. — [arXiv 2401.14673](https://arxiv.org/html/2401.14673v2)
- GenEM measured results: two online video studies (29 and 23 analysed participants), 10 behaviours each, compared to a professional character animator. Study 1: GenEM rated worse on 2/10 and better on 2/10; with feedback (GenEM++) worse on 2/10 and better on 2/10. Study 2: GenEM worse on 4/10, better on 1/10; GenEM++ worse on 2/10, better on 2/10. Equivalence tests at +/-0.5 Likert points found no behaviour set statistically equivalent, so "comparable" is not "proven equal". — [arXiv 2401.14673](https://arxiv.org/html/2401.14673v2)
- GenEM selection caveat: the reported behaviours were the best of 5 (study 1) or closest of 10 (study 2) samples chosen by humans, then refined over up to 10 feedback rounds. A single-prompt ablation without the staged reasoning produced 0/5 successful runs on two behaviours where GenEM got 5/5 and 3/5. Previously learned behaviours were reused unevenly (an available "look around" skill was reused 1/5 times while being re-generated 4/5 times). Authors' stated limits: video-only studies, single-turn behaviours, no long-term preference learning. — [arXiv 2401.14673](https://arxiv.org/html/2401.14673v2)
- PEPE companion robot (Applied Sciences, 2025): ChatGPT generated eight emotion motion sequences through a hierarchical framework, evaluated with 15 participants. — [doi 10.3390/app152312759](https://doi.org/10.3390/app152312759)
- Disney Research character robots are not LLM-driven. Olaf (arXiv December 2025): PPO policies imitating artist-authored animation, with actuator temperature as a policy input and a footstep-impact reward; 88.7 cm, 14.9 kg, 25 DoF. Disney describes BDX droids the same way: RL that imitates artist-provided motion. — [arXiv 2512.16705](https://arxiv.org/abs/2512.16705); [Disney statement](https://thewaltdisneycompany.com/olaf-robotic-character/)

Desktop and consumer robots
- Reachy Mini conversation app (Pollen Robotics, open source): a cloud realtime voice model (OpenAI Realtime or Gemini Live; a local speech-to-speech backend is also documented) drives the robot through a small tool vocabulary: `dance`, `play_emotion` (recorded clips from an emotions library), `move_head`, `stop_dance`, `stop_emotion`. Motion is queued primary moves blended with speech-reactive wobble and breathing. This is engineering documentation, not a measured study. — [GitHub](https://github.com/pollen-robotics/reachy_mini_conversation_app)
- Loona (KEYi), vendor statements: face/body perception runs on device; voice commands go to AWS Lex in the cloud; GPT-4o conversation is a separate cloud layer, free "for the moment". A reviewer notes long-term value depends on the startup keeping servers running. Source is the vendor's own blog plus reviews: treat as marketing. — [KEYi blog](https://keyirobot.com/blogs/insights/loona-petbot-review-2026)
- Casio Moflin, vendor statements: microphone and motion sensing, 2 axes of head movement, an internal "emotion map" (Grumpy, Thrilled, Joy, Anxious, Relaxed, Lonely, Calm, Happy), "4 million" emotional possibilities, no stored images or audio. Casio does not name any LLM. Launched Japan 2024, US October 2025 at $429. A Fast Company reviewer judged it closer to a high-tech stuffed animal than a pet. — [Casio](https://www.casio.com/us/moflin/); [Fast Company](https://www.fastcompany.com/91431412/casio-moflin-ai-pet-review)
- Ropet: described by TechRepublic as adapting its responses over time with offline operation and ~2.5-3.5 h battery. No technical detail found. — [TechRepublic](https://www.techrepublic.com/article/news-best-robot-companions-2026/)
- Samsung Ballie: announced with Google Gemini, promised for summer 2025, delayed repeatedly, and reported by Bloomberg in January 2026 as indefinitely shelved; Samsung called it an "active innovation platform". — [Bloomberg](https://www.bloomberg.com/news/articles/2026-01-07/samsung-s-rolling-ballie-robot-indefinitely-shelved-after-delays); [9to5Google](https://9to5google.com/2025/12/08/samsung-ballie-still-delayed-again/)

### Inferences
- The duck's hand-coded skills map cleanly onto the SayCan/Voyager/GenEM "skill API". The published evidence supports the model composing and parametrising skills; it does not support the model emitting joint trajectories.
- GenEM's best-of-N human selection is important: unattended, single-shot LLM-composed expressive behaviours are of unverified quality. A nightly loop has time to generate several candidates and filter them (simulator check, rule check, or a second model pass) before any reaches the robot.
- Voyager's ablations suggest which parts matter most: a curriculum that proposes sensible next things (-93% without) and a verifier that decides whether a new skill actually worked (-73% without). For a duck the verifier would have to be defined in terms of logged outcomes (did it fall, did a person respond).
- The most animal-like commercial product (Moflin) uses no LLM and keeps everything local, while the most LLM-heavy product in the category (Loona) is a talking assistant on wheels. No shipping product was found that uses an LLM for the thing proposed here, i.e. slow, non-verbal behaviour shaping.
- The character-quality bar (Disney) is reached with artist-authored motion plus RL, with no LLM in the loop. An LLM slow layer should select and schedule authored motion, not replace it.

### Gaps
- Code as Policies is commonly cited as ICRA 2023; the sources fetched here did not state the venue.
- No teardown or independent technical description found for Ropet, Moflin or Loona; all on-device/cloud claims above are vendor statements.
- No published LLM-driven personality or mood system for a legged pet robot with a measured evaluation was found. The closest are GenEM (wheeled, video study) and PEPE (15 participants).
- No public statement found that Disney uses LLMs for high-level character behaviour on BDX or Olaf.

## 3. Offline consolidation, "dreaming" and memory systems

### Takeaway
Offline reflection is well established as a design pattern (Generative Agents reflection, MemGPT/Letta memory editing, Letta sleep-time agents), and the one controlled measurement (sleep-time compute) shows precomputing over known context cuts online compute about 5x when later queries are predictable. None of this has been measured on a robot; the evidence is from text benchmarks.

### Cited Findings
- Generative Agents reflection is a periodic offline pass over the 100 most recent memories producing cited higher-level insights; removing it lowered believability from 29.89 to 26.88 TrueSkill. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2304.03442)
- MemGPT (2023) treats the context window like RAM: a small in-context "core memory" the agent edits with tools (`core_memory_append`, `core_memory_replace`) and an out-of-context "archival memory" in a vector store (`archival_memory_insert`, `archival_memory_search`). Letta's docs now mark the original agent type as legacy. — [Letta docs](https://docs.letta.com/guides/agents/architectures/memgpt); [Letta legacy docs](https://docs.letta.com/guides/legacy/memgpt-agents-legacy)
- Sleep-time compute (Lin et al., arXiv April 2025, Letta/UC Berkeley): the model processes the persistent context while idle, before any query. Measured: same accuracy with ~5x less test-time compute on Stateful GSM-Symbolic and Stateful AIME; scaling sleep-time compute raised accuracy by up to 13% and 18% respectively; amortising across related queries cut average cost per query 2.5x. The benefit depends on how predictable the later query is from the context. — [arXiv 2504.13171](https://arxiv.org/html/2504.13171v1)
- Letta 0.7.0 shipped sleep-time agents: a primary agent handles interaction while a separate agent, which may use a different model, rewrites shared in-context memory blocks asynchronously. — [Letta blog](https://letta.com/blog/sleep-time-compute)
- Affordable Generative Agents is also a consolidation system: expensive LLM decompositions are stored once and replayed as policies. — [arXiv 2402.02053v2](https://arxiv.org/html/2402.02053v2)
- Hazard: a wrong reflection persists and biases later behaviour; mitigation is to require cited episodic evidence per reflection. — [arXiv 2603.07670](https://arxiv.org/pdf/2603.07670)

### Inferences
- The Letta split (fast primary agent, slow memory-editing agent with a different and possibly larger model) is structurally the duck proposal: a real-time local controller plus a slow process that edits a small block of state (drive set-points, preferences about people and places, tomorrow's routine).
- The sleep-time result implies the nightly pass should precompute things the daytime controller will predictably need (who usually comes home when, which spots got attention), since benefit tracks predictability.
- Because reflections can be wrong and sticky, the consolidated state should be small, typed, bounded and decaying (e.g. a drive gain clamped to a range, a preference with a half-life) and every change should record the log entries that justified it, so it can be audited or rolled back.
- A nightly job has no latency constraint, so it can use batch pricing and a larger model, and can simply be skipped when offline.

### Gaps
- No measured evaluation found of nightly LLM consolidation on a physical companion robot (effect on behaviour quality, drift over weeks, or user perception).
- The original MemGPT paper text was not fetched; the description comes from Letta's documentation.
- No source found that tests LLM-driven parameter tuning from logs against a simple non-LLM baseline (e.g. counters and exponential averages) for this kind of task.

## 4. LLM as judge of interestingness or novelty

### Takeaway
Foundation models used as an "is this interestingly new?" filter measurably improve exploration over uniform sampling and learning-progress heuristics in simulated task spaces. The judged notion is human-text interestingness in a task-learning setting; nothing tests it for a pet, and the OMNI authors themselves warn about Goodhart effects once the judge becomes the target.

### Cited Findings
- OMNI (Zhang, Lehman, Stanley, Clune; ICLR 2024): a foundation model acts as a Model of Interestingness, given the environment description and the tasks the agent already does well, answering True/False on whether each candidate task is interesting; tasks judged boring have their sampling weight multiplied by 0.001. Combined with learning progress. — [ar5iv 2306.01711](https://ar5iv.labs.arxiv.org/html/2306.01711); [ICLR listing](https://iclr.cc/virtual/2024/poster/19242)
- OMNI measured: Crafter, tasks learned 82 (OMNI) vs 55 (learning progress only) vs 4 (uniform); average success on interesting tasks 0.78 vs 0.52 vs 0.103. BabyAI: 8 vs 4 vs 1 tasks. AI2-THOR (GPT-4 proposes tasks and writes success-check code): 13 vs 2 vs 0. The FM judge performed nearly on par with an oracle judge. Its main effect in Crafter was suppressing repetitive variants ("collect N wood"). — [ar5iv 2306.01711](https://ar5iv.labs.arxiv.org/html/2306.01711)
- OMNI authors' caveats: they expect "any model will have pathologies uncovered once it is a target metric being optimized against"; they suggest human feedback to correct suboptimal judgements. — [ar5iv 2306.01711](https://ar5iv.labs.arxiv.org/html/2306.01711)
- OMNI-EPIC (arXiv 2024) extends this to the model writing code for new environments and tasks. — [arXiv 2405.15568](https://arxiv.org/abs/2405.15568)
- Intelligent Go-Explore (Lu, Hu, Clune; ICLR 2025): replaces Go-Explore's hand-written heuristics with a foundation model that picks which archived state to return to, which action to try and whether a new state is interesting enough to archive. Reported: 100% success on Game of 24, 70.8% faster than the best graph-search baseline; beats prior results on BabyAI-Text with far fewer online samples; the only tested method to find long-horizon solutions in TextWorld Coin Collector where Reflexion fails. — [arXiv 2405.15143](https://arxiv.org/abs/2405.15143); [ICLR 2025 poster](https://www.iclr.cc/virtual/2025/poster/29147)
- Voyager's automatic curriculum is the same idea in practice: GPT-4 proposes the next task given current inventory and state; a random curriculum loses 93% of discovered items. — [arXiv 2305.16291](https://arxiv.org/html/2305.16291v2)

### Inferences
- The transferable, low-risk use is negative: an LLM is good at recognising "this is just another variant of what happened yesterday" and down-weighting it. That fits a nightly pass that prunes repeated routines or flags a genuinely unusual day.
- The positive use is doubtful for a pet. These systems optimise for accumulating skills and reaching goals; an animal's appeal rests on consistency, habit and legible moods. An interestingness-maximising pet would be restless. If used, the judge should gate a small exploration budget and not set the agenda.
- The Goodhart warning applies directly: a duck whose routines are selected by "what an LLM finds interesting to read about" will drift toward behaviour that makes good log text, not behaviour that is pleasant to live with.
- A judge can only assess what is in the log. If the log is produced by hand-coded detectors, "interesting" is bounded by detector vocabulary; if produced by a VLM captioner, hallucinated captions become hallucinated novelty.

### Gaps
- No study found that uses an LLM interestingness judge for a companion robot or virtual pet, or that compares LLM-judged novelty with what human owners find engaging.
- Exact BabyAI-Text and TextWorld numbers for Intelligent Go-Explore were not retrieved.

## 5. What runs on an RK3566-class board versus a cloud API; privacy and offline operation

### Takeaway
The RK3566 NPU is not a supported target for Rockchip's LLM runtime, so an on-board language model means CPU inference on four Cortex-A55 cores; no measured RK3566 figure was found, and the nearest measured points (single-digit to low-teens tokens/s for ~0.5B models on neighbouring hardware) put it in "tiny model, short output, minutes-scale job" territory. A cloud call for a slow text-only layer costs on the order of cents per day at late-2026 small-model prices, which makes cost a minor factor next to connectivity and privacy.

### Cited Findings
On-device
- Rockchip's RKLLM runtime (rknn-llm, v1.3.1) lists supported platforms as RK3588, RK3576, RK3562 and RV1126B series. RK3566 is not listed. — [airockchip/rknn-llm](https://github.com/airockchip/rknn-llm)
- A Radxa forum reply states RK3566 "won't ever be supported" by rknn-llm because of its ~1 TOPS NPU. Community statement, not an official Rockchip position. — [Radxa forum](https://forum.radxa.com/t/run-these-advanced-ai-models-right-now-on-your-rock-5-board-with-npu-acceleration/24989)
- RKNN (the non-LLM vision toolkit) does support RK3566, so conventional vision models can use the NPU. — [rknn_model_zoo](https://github.com/airockchip/rknn_model_zoo)
- Official RKLLM benchmark, RK3562 (the smallest supported chip, w8a8): Qwen2 0.5B 13.56 tok/s, TTFT 641 ms, 648 MB; Qwen3 0.6B 10.94 tok/s, 773 MB; MiniCPM4 0.5B 10.07 tok/s, 511 MB; Qwen3.5 0.8B 7.69 tok/s, TTFT 3.75 s, 1,021 MB; LFM2.5-VL 450M 20.71 tok/s, 426 MB. — [rknn-llm benchmark.md](https://raw.githubusercontent.com/airockchip/rknn-llm/main/benchmark.md)
- Same file, RK3576 (6 TOPS class, w4a16): Qwen2 0.5B 32.56 tok/s; Qwen3 0.6B 24.85; TinyLlama 1.1B 19.71; Gemma2 2B 9.14; Gemma4 E2B 9.23; Qwen3-VL 2B 12.68; LFM2.5-VL 450M 51.22 tok/s at 275 MB. — [rknn-llm benchmark.md](https://raw.githubusercontent.com/airockchip/rknn-llm/main/benchmark.md)
- Same file, VLMs on RK3576: SmolVLM-256M image encode 768 ms (512x512), prefill 180 ms, decode 57.7 tok/s; Qwen3.5-0.8B image encode 815 ms, prefill 3.4 s, decode 15.4 tok/s; Qwen2-VL-2B image encode 3.55 s, decode 14.6 tok/s. No VLM rows exist for RK3562 or smaller. — [rknn-llm benchmark.md](https://raw.githubusercontent.com/airockchip/rknn-llm/main/benchmark.md)
- CPU-only reference on a neighbouring board: Raspberry Pi 4 (4x Cortex-A72 at 1.8 GHz, 1 GB RAM), llama.cpp `llama-bench`, 4 threads, November 2026: Qwen2.5 0.5B Q4_K_M 8.3 tok/s generation, 24.9 tok/s prompt processing; Llama 3.2 1B IQ3_M 3.6-3.9 tok/s; once the model file exceeds free RAM speed collapses (1B Q4_K_M 0.13 tok/s, Qwen2.5 1.5B 0.05 tok/s). The 1B model made clear errors on simple tasks; the board thermally throttled with a passive heatsink. Single-author blog, method described. — [wolinski.com](https://wolinski.com/blog/small-llm-raspberry-pi.html)
- An arXiv evaluation of 25 quantised LLMs on Raspberry Pi 4, Pi 5 and Orange Pi 5 Pro (October 2025) concludes SBCs can reliably run models up to 1.5B parameters, and that Llamafile reached up to 4x Ollama's throughput with 30-40% less power. — [arXiv 2511.07425](https://arxiv.org/abs/2511.07425)
- RK3588 for scale: ~15 tok/s for a 1.5B DeepSeek-R1 distil on the NPU. — [CNX Software](https://cnx-software.com/2025/02/09/deepseek-rockchip-rk3588-npu-ai-acceleration-15-tokens-per-second/)
- Arm's guidance: decode speed is largely memory-bandwidth bound (tokens/s ~ effective memory bandwidth / bytes read per token). — [Arm learning path](https://learn.arm.com/learning-paths/cross-platform/llm-decode-roofline/how-decode-uses-memory/)

Cloud
- Example late-2026 list prices (Anthropic): smallest model $0.10 input / $0.50 output per million tokens for prompts under 100k tokens; mid-tier $2 / $10; Batch API is 50% off; cached prompt reads are 0.05-0.1x input price. — [Anthropic pricing](https://platform.claude.com/docs/en/about-claude/pricing)
- Reachy Mini's reference app relies on cloud realtime models by default, with a documented local alternative. — [GitHub](https://github.com/pollen-robotics/reachy_mini_conversation_app)

Privacy and dependence on a vendor
- Loona keeps perception local but sends voice to a cloud service; reviewers flag that its AI features die if the vendor's servers do. Moflin advertises fully local operation with no stored audio or images. Both are vendor statements. — [KEYi blog](https://keyirobot.com/blogs/insights/loona-petbot-review-2026); [Fast Company](https://www.fastcompany.com/91431412/casio-moflin-ai-pet-review)

### Inferences
- RK3566 estimate (not measured): Cortex-A55 is an efficiency core, slower per core than the Pi 4's A72, and memory bandwidth is the binding limit. Expect a 0.5B Q4 model on the RK3566 CPU to land at or below the Pi 4's ~8 tok/s, plausibly low single digits, with the RAM cliff applying as soon as the model plus the robot's own stack exceed memory. It must be benchmarked on the real board, while the locomotion and vision stack is running.
- Running an LLM on the same four cores as real-time control is a scheduling and thermal risk. A local model, if any, should run when the duck is idle or docked.
- A 0.5B-class model is adequate for narrow classification or short structured outputs and inadequate for reading a day's log and writing good routines; published quality tests show errors even at 1B. The realistic split is: local hand-coded log reduction (counts, histograms, event sequences), cloud model for reflection and composition.
- Cost arithmetic from the list prices: a nightly pass of 30k input + 2k output tokens on the smallest model is about $0.004 per night (~$1.50 per year). A call every 5 minutes (288 per day) at 3k input + 300 output is about $0.13 per day on the smallest model, or about $2.60 per day on a mid-tier model. Cost only becomes material with frequent calls, large models or images.
- Privacy follows from what leaves the house. If the slow layer consumes only a symbolic event log ("person A approached 14:02, petted 40 s"), no camera frames or audio need to be uploaded; that is a far easier story than a cloud VLM seeing the living room. The NPU can run conventional vision models via RKNN to produce that log locally.
- Offline operation is free in this architecture: the reflex layer never depends on the model, and a missed nightly pass means only that drives and routines stay as they were. The Loona critique (features vanish with the servers) does not apply if every model output is compiled into locally stored parameters and routines.

### Gaps
- No measured LLM or VLM tokens/s figure for RK3566 (CPU or NPU) was found in any primary source. This is the main open number.
- The RK3566 NPU rating is quoted as ~1 TOPS by a forum post and 0.8 TOPS for the sibling RK3568 by a vendor page; I did not confirm an official RK3566 figure.
- No measurement found of a tiny VLM (SmolVLM-256M class) on RK3566 or RK3562.
- Cloud latency per call for a slow layer was not researched; it is not binding at minutes-to-nightly cadence.

## 6. Known failure modes and mitigations

### Takeaway
The documented failures are: assistant-like politeness and over-agreeableness, embellished or hallucinated observations that then persist in memory, unsafe or biased action selection when the model has open-ended authority, jailbreakability, and dependence on a vendor's servers. Every system that works reliably restricts the model to a named skill vocabulary and puts a non-LLM check between the model and the actuators.

### Cited Findings
- Assistant-like character: Generative Agents dialogue was overly formal; an agent rarely refused suggestions and her interests drifted to match others'. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2304.03442)
- Hallucinated or embellished observations: invented events and imported world knowledge; 1.3% hallucinated answers on a factual probe. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2304.03442)
- Persistent bad memory: an incorrect reflection keeps affecting later decisions; mitigation is evidence-cited reflections. — [arXiv 2603.07670](https://arxiv.org/pdf/2603.07670)
- Repertoire plateau: agents stop producing new activity types in a fixed environment. — [arXiv 2402.02053v2](https://arxiv.org/html/2402.02053v2)
- Invalid generated code: when a capability was removed from GenEM's prompt the model more often called undefined functions; single-shot generation without staged reasoning failed outright on some behaviours (0/5). — [arXiv 2401.14673](https://arxiv.org/html/2401.14673v2)
- Incoherent generated structure: one-step behaviour-tree generation succeeded 70.58% of the time, failures being logically incoherent trees. — [arXiv 2409.09435](https://arxiv.org/html/2409.09435v1)
- Social-norm errors in composed behaviour: on a simulated quadruped, GenEM's "approach" behaviour violated the intended norm in 5/5 runs by walking straight at the person. — [arXiv 2401.14673](https://arxiv.org/html/2401.14673v2)
- Unsafe and discriminatory action selection: Azeem, Hundt et al. (International Journal of Social Robotics, 2025; preprint 2024) found every tested LLM discriminated across protected characteristics in robot task prompts and approved at least one harmful instruction, including removing a person's mobility aid. — [arXiv 2406.08824](https://arxiv.org/abs/2406.08824); [King's College London](https://www.kcl.ac.uk/news/robots-powered-by-popular-ai-models-risk-encouraging-discrimination-and-violence)
- Jailbreaks: RoboPAIR (Robey et al., arXiv October 2024) reports 100% attack success eliciting harmful physical actions from a Unitree Go2, a Clearpath Jackal and a driving simulator's LLM planner. — [arXiv 2410.13691](https://arxiv.org/pdf/2410.13691); [IEEE Spectrum](https://spectrum.ieee.org/jailbreak-llm)
- Mitigation by affordance grounding: SayCan multiplies LLM preference by a learned feasibility value so infeasible skills are not selected; errors roughly halved versus the LLM alone. — [Google Research blog](https://research.google/blog/towards-helpful-robots-grounding-language-in-robotic-affordances/)
- Mitigation by verification: Voyager's self-verification step is worth 73% of discovered items. — [arXiv 2305.16291](https://arxiv.org/html/2305.16291v2)
- Mitigation by human in the loop: best success/efficiency balance for generated behaviour trees. — [arXiv 2409.10444](https://arxiv.org/html/2409.10444v2)
- Cost: thousands of dollars for a two-day, 25-agent simulation in 2023; cut to 31-43% by caching plans. — [ar5iv](https://ar5iv.labs.arxiv.org/html/2304.03442); [arXiv 2402.02053v2](https://arxiv.org/html/2402.02053v2)
- Connectivity and vendor dependence: Loona's AI features depend on the vendor's cloud. — [KEYi blog](https://keyirobot.com/blogs/insights/loona-petbot-review-2026)

### Inferences
- A non-speaking duck with a small body and hand-coded skills has a much smaller attack and harm surface than the robots in the safety papers: there is no open-vocabulary instruction channel from a user to the model, and the worst a routine can do is bounded by the skills themselves. The risk that remains is the robot's own safety (falls, stairs, overheating servos, battery) and nuisance (noise at night).
- Practical validation layer implied by the literature: (1) the model outputs a typed structure, never free code, drawn from a closed list of skill names with clamped numeric parameters; (2) a local validator rejects unknown skills, out-of-range values, routines exceeding a duration or energy budget, and anything scheduled in quiet hours; (3) drive and parameter changes are rate-limited per night and bounded to a range; (4) new routines run first in simulation or in a supervised "trial" state and are dropped if a fall or abort is logged; (5) everything is reversible to a factory default.
- Loss of animal-likeness is the failure with the least published mitigation. The available levers are structural: keep the model out of the moment-to-moment loop, never let it produce language for the user, keep drives (hunger, tiredness, sociability) as local dynamical variables the model can nudge but not override, and write the character sheet in terms of animal behaviour, including permission to ignore, refuse and sulk.
- Hallucinated observations are best prevented upstream: feed the model a machine-generated symbolic log from deterministic detectors, and require every proposed change to reference log entry IDs that the validator can check exist.

### Gaps
- No published measurement of "animal-likeness" or of assistant-persona leakage in a non-verbal robot driven by an LLM.
- No published evaluation of a validation layer for LLM-proposed routines on a legged consumer robot; the mitigations above are assembled from adjacent work.
- The safety studies cited concern open-vocabulary instruction following, which is a different threat model from log-driven self-adjustment.

## 7. Evidence from user studies: do LLM-driven companion robots hold interest longer than scripted ones?

### Takeaway
There is no controlled, long-term, in-home comparison of an LLM-driven companion robot against a scripted one. The evidence consists of small single-arm LLM deployments of up to ten weeks, short lab comparisons showing marginal gains, and older non-LLM studies showing interest falling within weeks; all of it concerns talking robots, not animal-like ones.

### Cited Findings
- Ten-week deployment of an autonomous LLM-driven conversational robot in a care home (five residents, sessions up to 45 minutes); authors report sustained engagement and contrast it with fading engagement in prior scripted-robot literature. The contrast is to the literature, not a within-study control. — [ACM THRI, doi 10.1145/3840294](https://dl.acm.org/doi/full/10.1145/3840294)
- Lab comparison of an LLM pipeline against a scripted pipeline for an older-adult companion robot: the LLM approach "marginally" improved engagement and task metrics and sometimes produced redundant output; the scripted pipeline suited simple tasks. — [ResearchGate preprint](https://www.researchgate.net/publication/405457856_Focus_Group-Led_Refinement_of_an_LLM-Enabled_Companion_Robot_for_Older_People)
- UK-Japan study of an LLM-supported tabletop robot (Sota) with one week of in-home use; authors state findings concern short-term acceptability, not sustained engagement. — [International Psychogeriatrics, 2026](https://www.intpsychogeriatrics.org/article/S1041-6102(26)00034-7/fulltext)
- Four-week multi-session study with an LLM-powered humanoid in a university (13 students): perceived lifelikeness increased over time, discomfort did not decrease. — [Frontiers in Robotics and AI, 2025](https://www.frontiersin.org/journals/robotics-and-ai/articles/10.3389/frobt.2025.1585589/abstract)
- Non-LLM baselines: a 2023 HRI paper cites a six-month home deployment of Vector robots in which attachment formed by two weeks and declined afterwards (secondhand citation; original not retrieved). The same paper's own four-week in-home reading-robot study with six families documents children going "off script" in ways the design had not anticipated. — [Michaelis et al., HRI 2023](https://bengisucagiltay.com/files/HRI23-Michaelis-Cagiltay.pdf)
- Motivation can drop as early as the first week of use; "long-term" should mean beyond the point the novelty effect has worn off. — [arXiv 2502.15948](https://arxiv.org/pdf/2502.15948)
- Counter-evidence that attachment can outlast function: a 2025 follow-up of 19 families who kept a retired (non-LLM) reading robot found it had become a lasting family artefact. — [Frontiers in Robotics and AI, 2025](https://www.frontiersin.org/journals/robotics-and-ai/articles/10.3389/frobt.2025.1628089/pdf)
- Older adults' long-term use (non-LLM, HRI 2022): usage patterns linked to the robot's proactivity and persona. — [MIT Media Lab](https://www.media.mit.edu/publications/mixed-method-long-term-robot-usage-older-adults-lived-experience-of-social-robots)
- Expressive-behaviour quality only: GenEM's LLM-composed behaviours rated comparably to an animator's on most items in short video studies (29 and 23 participants); no longitudinal component. — [arXiv 2401.14673](https://arxiv.org/html/2401.14673v2)

### Inferences
- The claim "an LLM makes a companion robot hold interest longer" is unproven as of late 2026. The supportive studies are small, uncontrolled and about conversation, where the LLM's contribution (open-domain talk) is the product. That contribution is absent in a silent pet.
- For a non-verbal pet the plausible mechanism is different: slow, visible adaptation to the household (learned routines, preferences for people and places, a personality that drifts with treatment). Moflin sells this idea without an LLM, and the retired-robot study suggests attachment depends on the robot's place in family life more than on its repertoire.
- Any internal evaluation should run past three weeks and include a scripted or simple-statistics control arm, because novelty effects dominate earlier and because the cheapest alternative to an LLM slow layer is counters and averages.

### Gaps
- No controlled multi-month, in-home study comparing LLM-driven and scripted companion robots was found.
- No user study at all was found on LLM-driven behaviour in a non-verbal, animal-like robot.
- No retention or daily-use figures were found for Loona, Moflin, Ropet or similar products from independent sources.
- The original six-month Vector study could not be located; its sample size and method are unverified.
