package oceanus.l2

import chisel3._
import scala.collection.mutable.LinkedHashMap

case class L2ResetTreeBranch(
    name: String,
    localDepth: Int,
    padBefore: Int,
    consumers: Seq[String],
    trunk: String = ""
) {
  val totalDepth: Int = padBefore + localDepth
  val paddingRegisters: Seq[String] = (0 until padBefore).map(i => s"${name}_pad_${i}")
  val stageRegisters: Seq[String] = (0 until localDepth).map(i => s"${name}_stage_${i}")
}

class L2ResetTreeContext(
    root: Reset,
    val totalDepth: Int,
    asynchronous: Boolean = false,
    trunkCount: Int = 0
) {
  require(totalDepth >= 0, "Reset-tree total depth must be non-negative")
  require(trunkCount >= 0, "Reset-tree trunk count must be non-negative")
  require(asynchronous || trunkCount == 0, "Synchronous reset tree does not support asynchronous trunks")

  private val branchRegistry = LinkedHashMap.empty[String, L2ResetTreeBranch]
  private val subtreeRegistry = LinkedHashMap.empty[String, String]
  private val useTrunks = asynchronous && totalDepth > 0 && trunkCount > 0
  private var rootConsumerCount = 0

  private def stage(name: String, upstream: Bool, stageReset: Reset): Bool = {
    if (asynchronous) {
      withReset(stageReset.asAsyncReset) {
        RegNext(upstream, true.B).suggestName(name)
      }
    } else {
      withReset(root) {
        RegNext(upstream, true.B).suggestName(name)
      }
    }
  }

  private val trunks = if (useTrunks) {
    Seq.tabulate(trunkCount) { index =>
      stage(s"reset_trunk_$index", root.asBool, root)
    }
  } else {
    Seq.empty
  }

  private def allocateRootConsumer(name: String): Int = {
    require(name.nonEmpty, "Reset-tree consumer name must be non-empty")
    require(!branchRegistry.contains(name) && !subtreeRegistry.contains(name),
      s"Duplicate reset-tree consumer name: $name")
    val index = rootConsumerCount
    rootConsumerCount += 1
    index
  }

  def graph: Seq[L2ResetTreeBranch] = branchRegistry.values.toSeq

  def subtreeRoot(name: String): Reset = {
    val index = allocateRootConsumer(name)
    val trunk = if (useTrunks) s"reset_trunk_${index % trunkCount}" else ""
    subtreeRegistry += name -> trunk
    if (useTrunks) {
      trunks(index % trunkCount).asAsyncReset
    } else if (asynchronous) {
      root.asAsyncReset
    } else {
      root
    }
  }

  def branch(name: String, localDepth: Int = 1, consumers: Seq[String] = Seq.empty): Reset = {
    require(localDepth >= 0, s"Reset-tree branch $name has negative local depth: $localDepth")
    require(localDepth <= totalDepth,
      s"Reset-tree branch $name local depth $localDepth exceeds total depth $totalDepth")

    val padBefore = totalDepth - localDepth
    val branchIndex = allocateRootConsumer(name)
    val branchTrunk = if (useTrunks) s"reset_trunk_${branchIndex % trunkCount}" else ""
    branchRegistry += name -> L2ResetTreeBranch(name, localDepth, padBefore, consumers, branchTrunk)

    if (totalDepth == 0) {
      if (asynchronous) root.asAsyncReset else root
    } else {
      val branchRoot: Reset = if (useTrunks) trunks(branchIndex % trunkCount).asAsyncReset else root
      val padded = (0 until padBefore).foldLeft(branchRoot.asBool) {
        case (upstream, index) =>
          stage(s"${name}_pad_${index}", upstream, branchRoot)
      }
      val leaf = (0 until localDepth).foldLeft(padded) {
        case (upstream, index) =>
          stage(s"${name}_stage_${index}", upstream, branchRoot)
      }
      if (asynchronous) leaf.asAsyncReset else leaf
    }
  }

  def graphString: String = {
    val trunkLines = trunks.indices.map(index => s"L2_RESET_TREE_TRUNK name=reset_trunk_$index")
    val subtreeLines = subtreeRegistry.map { case (name, trunk) =>
      s"L2_RESET_TREE_SUBTREE name=$name trunk=${if (trunk.nonEmpty) trunk else "-"}"
    }
    val lines = graph.flatMap { entry =>
      Seq(
        s"L2_RESET_TREE_BRANCH name=${entry.name} localDepth=${entry.localDepth} " +
          s"padBefore=${entry.padBefore} totalDepth=${entry.totalDepth} " +
          s"trunk=${if (entry.trunk.nonEmpty) entry.trunk else "-"} " +
          s"consumers=${entry.consumers.mkString(",")}"
      ) ++ entry.paddingRegisters.map(register =>
        s"L2_RESET_TREE_PAD branch=${entry.name} register=$register"
      ) ++ entry.stageRegisters.map(register =>
        s"L2_RESET_TREE_STAGE branch=${entry.name} register=$register"
      )
    }
    (Seq(s"L2_RESET_TREE_GRAPH_BEGIN totalDepth=$totalDepth asynchronous=$asynchronous trunkCount=${trunks.length}") ++
      trunkLines ++ subtreeLines ++ lines :+ "L2_RESET_TREE_GRAPH_END").mkString("\n")
  }
}
