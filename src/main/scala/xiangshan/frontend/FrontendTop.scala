/***************************************************************************************
* Copyright (c) 2024-2025 Beijing Institute of Open Source Chip (BOSC)
* Copyright (c) 2020-2025 Institute of Computing Technology, Chinese Academy of Sciences
*
* XiangShan is licensed under Mulan PSL v2.
* You can use this software according to the terms and conditions of the Mulan PSL v2.
* You may obtain a copy of Mulan PSL v2 at:
*          http://license.coscl.org.cn/MulanPSL2
*
* THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
* EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
* MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
*
* See the Mulan PSL v2 for more details.
***************************************************************************************/

package xiangshan.frontend

import chisel3._
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tilelink._
import org.chipsalliance.cde.config.Parameters
import top.ArgParser
import top.Generator
import utility.PerfEvent
import xiangshan.XSCoreParameters
import xiangshan.XSCoreParamsKey

/**
 * Frontend 独立顶层。
 *
 * 用于在不例化整颗 XiangShan 的情况下单独编译/调试前端：把 [[Frontend]] 以及它内部的
 * ICache、InstrUncache 拿出来，TileLink 客户端端口接到一块占位 RAM 上，从而满足
 * diplomacy 的连接要求。
 *
 * 用法（在 XiangShan 根目录）：
 * {{{
 *   mill -i xiangshan.runMain xiangshan.frontend.FrontendTopMain --target-dir build/frontend --split-verilog
 * }}}
 */
class FrontendTop()(implicit p: Parameters) extends LazyModule {
  val frontend: Frontend = LazyModule(new Frontend())

  // ICache / InstrUncache 的 TileLink 客户端需要一个 manager 才能完成 diplomacy 绑定。
  // 这里用只读的 TLRAM 充当“假内存”，只用于前端单独的编译与连通性调试。
  private val icacheMem  = LazyModule(new TLRAM(AddressSet(0x8000_0000L, 0xffffL), beatBytes = 32))
  private val uncacheMem = LazyModule(new TLRAM(AddressSet(0x9000_0000L, 0xffffL), beatBytes = 32))

  icacheMem.node  := frontend.inner.icache.clientNode
  uncacheMem.node := frontend.inner.instrUncache.clientNode

  // ICache 的控制寄存器是一个 TLRegisterNode（manager），单独编译时挂一个空的 master
  frontend.inner.icache.ctrlUnitOpt.foreach { ctrl =>
    val stub = LazyModule(new FrontendTLStubMaster)
    ctrl.node := stub.node
  }

  lazy val module: FrontendTopImp = new FrontendTopImp(this)
}

class FrontendTopImp(outer: FrontendTop) extends LazyModuleImp(outer) {
  val io:      FrontendIO     = IO(outer.frontend.module.io.cloneType)
  val io_perf: Vec[PerfEvent] = IO(outer.frontend.module.io_perf.cloneType)

  io <> outer.frontend.module.io
  io_perf <> outer.frontend.module.io_perf
}

/** 永远不发请求的空 TileLink master，只为让前端里的 manager 节点能绑定上。 */
class FrontendTLStubMaster()(implicit p: Parameters) extends LazyModule {
  val node: TLClientNode = TLClientNode(Seq(TLMasterPortParameters.v1(
    Seq(TLMasterParameters.v1(name = "FrontendStub", sourceId = IdRange(0, 1)))
  )))

  lazy val module: LazyModuleImp = new LazyModuleImp(this) {
    val (out, _) = node.out(0)
    out.a.valid := false.B
    out.a.bits  := DontCare
    out.d.ready := true.B
  }
}

object FrontendTopMain extends App {
  // 默认使用 DefaultConfig，命令行参数（如 --target-dir / --split-verilog）照常透传
  val cliArgs =
    if (args.isEmpty) Array("--target", "systemverilog", "--target-dir", "build/frontend", "--split-verilog")
    else args
  val (config, firrtlOpts, firtoolOpts) = ArgParser.parse(cliArgs)
  implicit val p: Parameters = config.alterPartial {
    case XSCoreParamsKey => XSCoreParameters()
  }

  val top = DisableMonitors(p => LazyModule(new FrontendTop()(p)))(p)
  Generator.execute(firrtlOpts, top.module, firtoolOpts)
  println("[FrontendTop] elaboration done")
}
