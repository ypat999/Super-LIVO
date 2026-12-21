from pathlib import Path

p = Path("/home/ywj/git/Super-LIVO/solution_b_tight_coupled/super_livo_visual_b/src/pipeline/visual_pipeline.cpp")
s = p.read_text()

def remove_function(s, signature, next_signature):
    a = s.index(signature)
    b = s.index(next_signature, a)
    return s[:a] + s[b:]

s = remove_function(
    s,
    "void VisualPipeline::pushOwnPoseSample(",
    "bool VisualPipeline::poseAtStamp(",
)
s = remove_function(
    s,
    "void VisualPipeline::buildLidarPrior(",
    "std::vector<FeatureTrack> VisualPipeline::assembleTracks(",
)
p.write_text(s)
print("removed legacy functions")
