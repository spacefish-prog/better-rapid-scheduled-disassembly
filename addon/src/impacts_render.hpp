// missile_fx impacts: D3D11 side. Uploads the camera-relative primitives (impacts_sim.hpp), binned into 32 px screen
// tiles, and runs impacts.hlsl over the back buffer with DCS's depth. Our own device-context state object is swapped
// in for the draw and swapped back afterwards, so DCS's pipeline state is restored exactly. The shader is compiled from a file at run time and recompiled when the file changes; a failed compile is
// logged and the previous shader keeps running.
#pragma once
#include "impacts_bin.hpp"

#include <windows.h>
#include <d3d11_1.h>
#include <d3dcompiler.h>

#include <cmath>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

namespace mfx {

class ImpactsRenderer {
public:
	using LogFn = std::function<void(const char*)>;

	void release()
	{
		rel(vs_); rel(ps_ms_); rel(ps_ss_); rel(cb_); rel(blend_); rel(rs_); rel(dss_); rel(state_);
		rel(noise_srv_); rel(noise_tex_); rel(noise_smp_);
		rel(ps_dms_); rel(ps_dss_); rel(dss_write_); rel(aux_tex_); rel(aux_rtv_); rel(aux_srv_); rel(dsv_); dsv_res_ = nullptr; aux_w_ = aux_h_ = aux_n_ = 0;
		rel(ps_probe_); rel(rs_scissor_); rel(cb_probe_);
		rel(ps_hgm_); rel(ps_hgs_); rel(ps_hput_); rel(cb_heal_); rel(blend_rgb_); rel(heal_tex_); rel(heal_rtv_); rel(heal_srv_); heal_w_ = 0;
		rel(ps_upm_); rel(ps_ups_); rel(cb_up_); rel(lo_tex_); rel(lo_rtv_); rel(lo_srv_); rel(loa_tex_); rel(loa_rtv_); rel(loa_srv_); lo_w_ = lo_h_ = 0;
		rel(light_srv_); rel(light_tex_); light_w_ = 0;
		rel(ps_glow_); rel(cb_glow_); rel(clamp_smp_); rel(cloud_srv_); cloud_res_ = nullptr; cloud_slices_ = 0;
		rel(scene_srv_); scene_res_ = nullptr; rel(scene_rtv_); scene_rtv_res_ = nullptr;
		for (auto& b : bufs_) { rel(b.buf); rel(b.srv); b.cap = 0; }
		rel(depth_srv_); depth_res_ = nullptr;
		rel(bb_rtv_); bb_tex_ = nullptr;
		for (auto& q : q_) { rel(q.disj); rel(q.a); rel(q.b); q.pending = false; }
		dev_ = nullptr;
		shader_time_ = {};
	}

	// (re)compiles when the file changed; returns true when a shader is available
	bool ensure(ID3D11Device* dev, const std::wstring& hlsl_path, const LogFn& log)
	{
		if (dev != dev_) { release(); dev_ = dev; }
		if (!dev_) return false;
		WIN32_FILE_ATTRIBUTE_DATA fa;
		if (GetFileAttributesExW(hlsl_path.c_str(), GetFileExInfoStandard, &fa) &&
		    std::memcmp(&fa.ftLastWriteTime, &shader_time_, sizeof shader_time_) != 0) {
			shader_time_ = fa.ftLastWriteTime;
			compile(hlsl_path, log);
		}
		if (!state_) {
			ID3D11Device1* d1 = nullptr;
			if (SUCCEEDED(dev_->QueryInterface(__uuidof(ID3D11Device1), reinterpret_cast<void**>(&d1)))) {
				D3D_FEATURE_LEVEL fl = dev_->GetFeatureLevel(), got;
				if (FAILED(d1->CreateDeviceContextState(0, &fl, 1, D3D11_SDK_VERSION, __uuidof(ID3D11Device), &got, &state_)))
					log("impacts: CreateDeviceContextState failed - not drawing");
				d1->Release();
			}
			D3D11_BLEND_DESC bd{};
			bd.RenderTarget[0].BlendEnable = TRUE;
			bd.RenderTarget[0].SrcBlend = D3D11_BLEND_ONE; bd.RenderTarget[0].DestBlend = D3D11_BLEND_SRC_ALPHA; bd.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
			bd.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ZERO; bd.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_ONE; bd.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
			bd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_RED | D3D11_COLOR_WRITE_ENABLE_GREEN | D3D11_COLOR_WRITE_ENABLE_BLUE;
			dev_->CreateBlendState(&bd, &blend_);
			D3D11_RASTERIZER_DESC rsd{};
			rsd.FillMode = D3D11_FILL_SOLID; rsd.CullMode = D3D11_CULL_NONE; rsd.DepthClipEnable = FALSE; rsd.ScissorEnable = TRUE;
			dev_->CreateRasterizerState(&rsd, &rs_scissor_);
			D3D11_BUFFER_DESC pbd{16, D3D11_USAGE_DYNAMIC, D3D11_BIND_CONSTANT_BUFFER, D3D11_CPU_ACCESS_WRITE, 0, 0};
			dev_->CreateBuffer(&pbd, nullptr, &cb_probe_);
			dev_->CreateBuffer(&pbd, nullptr, &cb_heal_);
			D3D11_BLEND_DESC nb{};
			nb.RenderTarget[0].BlendEnable = FALSE;
			nb.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_RED | D3D11_COLOR_WRITE_ENABLE_GREEN | D3D11_COLOR_WRITE_ENABLE_BLUE;
			dev_->CreateBlendState(&nb, &blend_rgb_);
			D3D11_RASTERIZER_DESC rd{};
			rd.FillMode = D3D11_FILL_SOLID; rd.CullMode = D3D11_CULL_NONE; rd.DepthClipEnable = FALSE;
			dev_->CreateRasterizerState(&rd, &rs_);
			D3D11_DEPTH_STENCIL_DESC dd{};
			dd.DepthEnable = FALSE; dd.StencilEnable = FALSE;
			dev_->CreateDepthStencilState(&dd, &dss_);
			D3D11_DEPTH_STENCIL_DESC dw{};   // the depth pass: write ours where we are nearer (reversed depth: greater = nearer)
			dw.DepthEnable = TRUE; dw.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL; dw.DepthFunc = D3D11_COMPARISON_GREATER; dw.StencilEnable = FALSE;
			dev_->CreateDepthStencilState(&dw, &dss_write_);
			D3D11_BUFFER_DESC cbd{sizeof(FrameCB), D3D11_USAGE_DYNAMIC, D3D11_BIND_CONSTANT_BUFFER, D3D11_CPU_ACCESS_WRITE, 0, 0};
			dev_->CreateBuffer(&cbd, nullptr, &cb_);
		}
		if (!noise_srv_) {   // billow noise: the CPU's baked bytes, filtered by the hardware (impacts_sim.hpp NoiseTex)
			const NoiseTex& T = noise_tex();
			D3D11_TEXTURE3D_DESC td{UINT(NoiseTex::N), UINT(NoiseTex::N), UINT(NoiseTex::N), UINT(NoiseTex::LEVELS), DXGI_FORMAT_R8G8B8A8_UNORM,
			                        D3D11_USAGE_IMMUTABLE, D3D11_BIND_SHADER_RESOURCE, 0, 0};
			D3D11_SUBRESOURCE_DATA sd[NoiseTex::LEVELS];   // RGBA and its smaller copies, as the CPU made them
			for (int l = 0; l < NoiseTex::LEVELS; l++) {
				const UINT n = UINT(NoiseTex::N >> l);
				sd[l] = D3D11_SUBRESOURCE_DATA{T.mip[size_t(l)].data(), n * 4, n * n * 4};
			}
			if (SUCCEEDED(dev_->CreateTexture3D(&td, sd, &noise_tex_))) dev_->CreateShaderResourceView(noise_tex_, nullptr, &noise_srv_);
			D3D11_SAMPLER_DESC smp{};
			smp.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
			smp.AddressU = smp.AddressV = smp.AddressW = D3D11_TEXTURE_ADDRESS_WRAP;
			smp.MaxLOD = D3D11_FLOAT32_MAX;
			dev_->CreateSamplerState(&smp, &noise_smp_);
			if (!noise_srv_ || !noise_smp_) log("impacts: billow noise texture could not be created - billows stay smooth");
		}
		return vs_ && ps_ss_ && ps_ms_ && state_ && blend_ && rs_ && dss_ && cb_;
	}

	// draws into back buffer bb using depth resource (may be null). Returns false (and draws nothing) on any failure.
	std::string light_note;   // (what the scene light did last, for the log: format, samples, made or why not)
	bool draw(ID3D11DeviceContext* ctx, ID3D11Texture2D* bb, ID3D11Resource* depth, const CamView& cv, const Binned& B,
	          int tile, uint32_t debug_flags, const LogFn& log, float gain = 1.0f, float expo_cur = 0.0f, float expo_ref = 0.0f,
	          float glow_gain = 1.0f, float depth_write_alpha = 0.0f, float scene_light = 0.0f, float scene_light_mip = 5.0f,
	          const CamView* full = nullptr, ID3D11Buffer* dcs_ctx = nullptr)
	{
		// dcs_ctx: DCS's own context constants for this pass (impacts.hlsl DcsContext): every shape moved by its exact camera
		// full: drawing at half size - cv (and B's tiles) are the half-size view, full the scene's own (see ps_up)
		if (!dev_ || B.list.empty()) return false;
		const bool half = full != nullptr && ps_upm_ && ps_ups_ && cb_up_ && lo_for(UINT(cv.W), UINT(cv.H));
		if (full && !half) return false;   // (the caller draws at full size instead)
		ID3D11DeviceContext1* c1 = nullptr;
		if (FAILED(ctx->QueryInterface(__uuidof(ID3D11DeviceContext1), reinterpret_cast<void**>(&c1)))) return false;
		bool ok = upload(ctx, 0, B.tubes.data(), B.tubes.size(), sizeof(GTube)) &&
		          upload(ctx, 1, B.blobs.data(), B.blobs.size(), sizeof(GBlob)) &&
		          upload(ctx, 2, B.range.data(), B.range.size() / 2, 8) &&
		          upload(ctx, 3, B.list.data(), B.list.size(), 4) &&
		          rtv_for(bb);
		bool ms = false;
		ID3D11ShaderResourceView* dsrv = ok ? depth_view(depth, ms, log) : nullptr;
		D3D11_TEXTURE2D_DESC dtd{};
		if (dsrv) {
			ID3D11Texture2D* dt = nullptr;
			if (SUCCEEDED(depth->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&dt)))) { dt->GetDesc(&dtd); dt->Release(); }
		}
		if (ok) {
			FrameCB f{};
			// each pixel's ray follows the upscaler's sub-pixel camera shift, so our bursts hold still in its reconstruction
			const V3 fj = cv.fwd - cv.right * (cv.jx * cv.tan_h) - cv.up * (cv.jy * cv.tan_v);
			f.camF[0] = float(fj.x); f.camF[1] = float(fj.y); f.camF[2] = float(fj.z); f.camF[3] = float(cv.tan_h);
			f.camR[0] = float(cv.right.x); f.camR[1] = float(cv.right.y); f.camR[2] = float(cv.right.z); f.camR[3] = float(cv.tan_v);
			f.camU[0] = float(cv.up.x); f.camU[1] = float(cv.up.y); f.camU[2] = float(cv.up.z); f.camU[3] = float(cv.near_m);
			f.screen[0] = float(cv.W); f.screen[1] = float(cv.H); f.screen[2] = 1.0f / cv.W; f.screen[3] = 1.0f / cv.H;
			f.tiles[0] = uint32_t(B.tiles_x); f.tiles[1] = uint32_t(B.tiles_y); f.tiles[2] = uint32_t(tile); f.tiles[3] = debug_flags;
			f.depthInfo[0] = dsrv ? 1.0f : 0.0f; f.depthInfo[1] = gain; f.depthInfo[2] = float(dtd.Width); f.depthInfo[3] = float(dtd.Height);
			f.expo[0] = expo_cur; f.expo[1] = expo_ref; f.expo[2] = (expo_cur > 0 && expo_ref > 0) ? 1.0f : 0.0f; f.expo[3] = glow_gain;
			f.noise[0] = float(B.nz.amp); f.noise[1] = float(B.nz.edge); f.noise[2] = float(B.nz.freq); f.noise[3] = float(B.nz.on);
			f.noise2[0] = float(B.nz.detail); f.noise2[1] = float(B.nz.detail_freq); f.noise2[2] = float(NoiseTex::N); f.noise2[3] = float(B.nz.relief);
			f.sun[0] = float(B.nz.sun.x); f.sun[1] = float(B.nz.sun.y); f.sun[2] = float(B.nz.sun.z); f.sun[3] = float(B.nz.lod_bias);
			f.noise3[0] = float(B.nz.bulge_m); f.noise3[1] = float(2.0 * cv.tan_v / std::max(cv.H, 1));   // one pixel's angle
			f.noise3[2] = depth_write_alpha;
			f.noise3[3] = B.layers > 0 ? float(B.layer_sharp) : 0.0f;
			f.noise4[0] = float(B.nz.surface); f.noise4[1] = float(B.nz.shape); f.noise4[2] = float(B.nz.crease); f.noise4[3] = float(B.nz.rim);
			f.noise5[0] = float(B.nz.sharp); f.noise5[1] = float(B.nz.wisp); f.noise5[2] = float(B.nz.wisp_freq); f.noise5[3] = float(B.nz.roll);
			f.lift[0] = float(B.nz.lift_top); f.lift[1] = 0.0f; f.lift[2] = scene_light_mip; f.lift[3] = float(B.nz.glow_through);   // (lift.y: scene light, set below once its copy is made)
			f.noise6[0] = float(B.nz.c_detail); f.noise6[1] = float(B.nz.c_edge); f.noise6[2] = float(B.nz.c_wisp); f.noise6[3] = float(B.nz.c_sharp);
			f.lift[1] = scene_light > 0 && light_ok_for(bb) ? scene_light : 0.0f;
			f.order[0] = float(B.order_lo); f.order[1] = float(B.order_k); f.order[2] = B.order_k > 0 ? 1.0f : 0.0f; f.order[3] = 0.0f;
			f.camPos[0] = float(cv.pos.x); f.camPos[1] = float(cv.pos.y); f.camPos[2] = float(cv.pos.z); f.camPos[3] = dcs_ctx ? 1.0f : 0.0f;
			D3D11_MAPPED_SUBRESOURCE m;
			if (FAILED(ctx->Map(cb_, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) ok = false;
			else { std::memcpy(m.pData, &f, sizeof f); ctx->Unmap(cb_, 0); }
		}
		if (ok) {
			ID3DDeviceContextState* prev = nullptr;
			c1->SwapDeviceContextState(state_, &prev);
			D3D11_VIEWPORT vp{0, 0, float(cv.W), float(cv.H), 0, 1};
			ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
			ctx->IASetInputLayout(nullptr);
			ctx->VSSetShader(vs_, nullptr, 0);
			ctx->PSSetShader(ms ? ps_ms_ : ps_ss_, nullptr, 0);
			ID3D11ShaderResourceView* srvs[6] = {bufs_[0].srv, bufs_[1].srv, bufs_[2].srv, bufs_[3].srv, dsrv, noise_srv_};
			ctx->PSSetShaderResources(0, 6, srvs);
			// the game's own light round each pixel (city lights, fires, ...): the picture as it is before our smoke, blurred
			// down its mip chain, read by the smoke at its pixel (the project lead 2026-12-18: "the stock smoke is
			// illuminated by the city nearby, we need ours to be as well")
			if (scene_light > 0 && light_for(ctx, bb)) ctx->PSSetShaderResources(12, 1, &light_srv_);
			ctx->PSSetSamplers(0, 1, &noise_smp_);
			ctx->PSSetConstantBuffers(0, 1, &cb_);
			if (dcs_ctx) ctx->PSSetConstantBuffers(5, 1, &dcs_ctx);
			// writing depth: our smoke's depth + opacity go to an extra target (same size / samples as the picture),
			// then a depth-only pass writes them into DCS's scene depth
			const bool wd = depth_write_alpha > 0 && dsrv && aux_for(bb, ms) && dsv_for(depth) && ps_dms_ && ps_dss_ && dss_write_;
			ID3D11RenderTargetView* main_rtv = bb_rtv_;
			if (half) {
				// the smoke at half size into the small targets (no blending: each pixel's own value; none = no smoke)
				const float none_c[4] = {0, 0, 0, 1}, zero[4] = {0, 0, 0, 0};
				ctx->ClearRenderTargetView(lo_rtv_, none_c);
				ctx->ClearRenderTargetView(loa_rtv_, zero);
				ID3D11RenderTargetView* rts[2] = {lo_rtv_, loa_rtv_};
				ctx->OMSetRenderTargets(2, rts, nullptr);
				ctx->OMSetBlendState(nullptr, nullptr, 0xffffffff);
				ctx->OMSetDepthStencilState(dss_, 0);
				ctx->RSSetState(rs_);
				ctx->RSSetViewports(1, &vp);
				q_begin(ctx);
				ctx->Draw(3, 0);
				// then into the scene at full size
				ctx->OMSetRenderTargets(0, nullptr, nullptr);
				D3D11_MAPPED_SUBRESOURCE mu;
				if (SUCCEEDED(ctx->Map(cb_up_, 0, D3D11_MAP_WRITE_DISCARD, 0, &mu))) {
					const float u[4] = {float(cv.W), float(cv.H), float(full->W), float(full->H)};
					std::memcpy(mu.pData, u, sizeof u);
					ctx->Unmap(cb_up_, 0);
				}
				ctx->PSSetConstantBuffers(3, 1, &cb_up_);
				ID3D11ShaderResourceView* lo2[2] = {lo_srv_, loa_srv_};
				ctx->PSSetShaderResources(7, 2, lo2);
				ctx->PSSetShader(ms ? ps_upm_ : ps_ups_, nullptr, 0);
				const D3D11_VIEWPORT vpf{0, 0, float(full->W), float(full->H), 0, 1};
				ctx->RSSetViewports(1, &vpf);
			}
			if (wd) {
				const float zero[4] = {0, 0, 0, 0};
				ctx->ClearRenderTargetView(aux_rtv_, zero);
				ID3D11RenderTargetView* rts[2] = {main_rtv, aux_rtv_};
				ctx->OMSetRenderTargets(2, rts, nullptr);
			} else {
				ctx->OMSetRenderTargets(1, &main_rtv, nullptr);
			}
			const float bf[4] = {0, 0, 0, 0};
			ctx->OMSetBlendState(blend_, bf, 0xffffffff);
			ctx->OMSetDepthStencilState(dss_, 0);
			ctx->RSSetState(rs_);
			if (!half) { ctx->RSSetViewports(1, &vp); q_begin(ctx); }
			ctx->Draw(3, 0);
			if (half) { ID3D11ShaderResourceView* off2[2] = {}; ctx->PSSetShaderResources(7, 2, off2); }
			if (wd) {
				ID3D11ShaderResourceView* off[1] = {nullptr};
				ctx->PSSetShaderResources(4, 1, off);   // the scene depth becomes the depth target: not also a texture
				ctx->OMSetRenderTargets(0, nullptr, dsv_);
				ctx->PSSetShaderResources(6, 1, &aux_srv_);
				ctx->PSSetShader(ms ? ps_dms_ : ps_dss_, nullptr, 0);
				ctx->OMSetDepthStencilState(dss_write_, 0);
				ctx->Draw(3, 0);
				ctx->PSSetShaderResources(6, 1, off);
				depth_written = true;
			} else {
				depth_written = false;
			}
			q_end(ctx);
			ID3D11ShaderResourceView* none[6] = {};
			ctx->PSSetShaderResources(0, 6, none);
			if (dcs_ctx) { ID3D11Buffer* nb = nullptr; ctx->PSSetConstantBuffers(5, 1, &nb); }
			{ ID3D11ShaderResourceView* n1 = nullptr; ctx->PSSetShaderResources(12, 1, &n1); }
			ctx->OMSetRenderTargets(0, nullptr, nullptr);
			c1->SwapDeviceContextState(prev, nullptr);
			if (prev) prev->Release();
		}
		c1->Release();
		return ok;
	}

	// cloud occlusion probes: for each (x, y, size, raw depth) a size x size pixel patch of that depth written into the
	// scene depth where it is nearer than what is there. Returns false (nothing written) on any failure.
	struct Probe { int x, y, size; float raw; };
	bool probes(ID3D11DeviceContext* ctx, ID3D11Resource* depth, int W, int H, const std::vector<Probe>& P)
	{
		if (!dev_ || P.empty() || !ps_probe_ || !rs_scissor_ || !cb_probe_ || !dss_write_ || !vs_ || !state_ || !depth || !dsv_for(depth)) return false;
		ID3D11DeviceContext1* c1 = nullptr;
		if (FAILED(ctx->QueryInterface(__uuidof(ID3D11DeviceContext1), reinterpret_cast<void**>(&c1)))) return false;
		ID3DDeviceContextState* prev = nullptr;
		c1->SwapDeviceContextState(state_, &prev);
		D3D11_VIEWPORT vp{0, 0, float(W), float(H), 0, 1};
		ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
		ctx->IASetInputLayout(nullptr);
		ctx->VSSetShader(vs_, nullptr, 0);
		ctx->PSSetShader(ps_probe_, nullptr, 0);
		ctx->PSSetConstantBuffers(1, 1, &cb_probe_);
		ctx->OMSetRenderTargets(0, nullptr, dsv_);
		ctx->OMSetDepthStencilState(dss_write_, 0);
		ctx->RSSetState(rs_scissor_);
		ctx->RSSetViewports(1, &vp);
		for (const Probe& p : P) {
			D3D11_MAPPED_SUBRESOURCE m;
			if (FAILED(ctx->Map(cb_probe_, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) continue;
			const float v[4] = {p.raw, 0, 0, 0};
			std::memcpy(m.pData, v, sizeof v);
			ctx->Unmap(cb_probe_, 0);
			D3D11_RECT r{p.x, p.y, p.x + p.size, p.y + p.size};
			ctx->RSSetScissorRects(1, &r);
			ctx->Draw(3, 0);
		}
		ctx->OMSetRenderTargets(0, nullptr, nullptr);
		c1->SwapDeviceContextState(prev, nullptr);
		if (prev) prev->Release();
		c1->Release();
		return true;
	}

	// probe heal: for each window (x, y = top-left in screen px, size S), refill its inside from its border, colour only
	struct HealWin { int x, y; };
	bool heal_probes(ID3D11DeviceContext* ctx, ID3D11Texture2D* scene, int S, const std::vector<HealWin>& Wn, const LogFn& log)
	{
		if (!dev_ || Wn.empty() || !ps_hgm_ || !ps_hgs_ || !ps_hput_ || !cb_heal_ || !blend_rgb_ || !rs_scissor_ || !vs_ || !state_) return false;
		D3D11_TEXTURE2D_DESC sd;
		scene->GetDesc(&sd);
		const int n = int(Wn.size());
		if (!heal_for(S * n, S) || !scene_views(scene, log)) return false;
		ID3D11DeviceContext1* c1 = nullptr;
		if (FAILED(ctx->QueryInterface(__uuidof(ID3D11DeviceContext1), reinterpret_cast<void**>(&c1)))) return false;
		ID3DDeviceContextState* prev = nullptr;
		c1->SwapDeviceContextState(state_, &prev);
		ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
		ctx->IASetInputLayout(nullptr);
		ctx->VSSetShader(vs_, nullptr, 0);
		ctx->PSSetConstantBuffers(2, 1, &cb_heal_);
		ctx->OMSetDepthStencilState(dss_, 0);
		ctx->RSSetState(rs_scissor_);
		const float bf[4] = {0, 0, 0, 0};
		ctx->OMSetBlendState(blend_rgb_, bf, 0xffffffff);
		auto setcb = [&](float x, float y, float col) {
			D3D11_MAPPED_SUBRESOURCE m;
			if (FAILED(ctx->Map(cb_heal_, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) return false;
			const float v[4] = {x, y, col, float(S)};
			std::memcpy(m.pData, v, sizeof v);
			ctx->Unmap(cb_heal_, 0);
			return true;
		};
		// pass 1: the fills, from the scene
		D3D11_VIEWPORT vp1{0, 0, float(heal_w_), float(S), 0, 1};
		ctx->RSSetViewports(1, &vp1);
		ctx->OMSetRenderTargets(1, &heal_rtv_, nullptr);
		ctx->PSSetShaderResources(10, 1, &scene_srv_);
		ctx->PSSetShader(sd.SampleDesc.Count > 1 ? ps_hgm_ : ps_hgs_, nullptr, 0);
		for (int i = 0; i < n; i++) {
			if (!setcb(float(Wn[i].x), float(Wn[i].y), float(i * S))) continue;
			D3D11_RECT r{i * S, 0, (i + 1) * S, S};
			ctx->RSSetScissorRects(1, &r);
			ctx->Draw(3, 0);
		}
		ID3D11ShaderResourceView* off[1] = {nullptr};
		ctx->PSSetShaderResources(10, 1, off);
		// pass 2: the inside of each window back into the scene
		D3D11_VIEWPORT vp2{0, 0, float(sd.Width), float(sd.Height), 0, 1};
		ctx->RSSetViewports(1, &vp2);
		ctx->OMSetRenderTargets(1, &scene_rtv_, nullptr);
		ctx->PSSetShaderResources(11, 1, &heal_srv_);
		ctx->PSSetShader(ps_hput_, nullptr, 0);
		for (int i = 0; i < n; i++) {
			if (!setcb(float(Wn[i].x), float(Wn[i].y), float(i * S))) continue;
			D3D11_RECT r{Wn[i].x + 1, Wn[i].y + 1, Wn[i].x + S - 1, Wn[i].y + S - 1};
			ctx->RSSetScissorRects(1, &r);
			ctx->Draw(3, 0);
		}
		ctx->PSSetShaderResources(11, 1, off);
		ctx->OMSetRenderTargets(0, nullptr, nullptr);
		c1->SwapDeviceContextState(prev, nullptr);
		if (prev) prev->Release();
		c1->Release();
		return true;
	}

	// night cloud glow (impacts.hlsl ps_cloud_glow): each patch added into the HDR scene bb (the scene's size W x H) where
	// DCS's cloud march `cloud` (this frame's) has cloud. Returns false (nothing drawn) on any failure.
	// kind 0, in the cloud: x, y its centre (scene px), z 1 / spread^2 (px); kind 1, under the base: x, y, z the burst from the camera (m)
	struct GlowGpu { float x, y, z, kind; float r, g, b, pad; };
	std::string glow_note;   // (what the glow pass did last, for the status file)
	bool cloud_glow(ID3D11DeviceContext* ctx, ID3D11Texture2D* bb, ID3D11Resource* cloud, int W, int H, const std::vector<GlowGpu>& S,
	                float expo_ref, float glow_gain, float gain, float mask_pow, const float structure[4],
	                const float cam[12], const LogFn& log)
	{
		if (!dev_ || S.empty() || W <= 0 || H <= 0) return false;
		if (!ps_glow_ || !vs_ || !state_ || !blend_ || !rs_ || !dss_) { glow_note = "shader not ready"; return false; }
		if (!cloud) { glow_note = "no cloud march this frame"; return false; }
		if (!cloud_view(cloud, log) || !rtv_for(bb)) return false;
		if (!cb_glow_) { D3D11_BUFFER_DESC cbd{sizeof(GlowCB), D3D11_USAGE_DYNAMIC, D3D11_BIND_CONSTANT_BUFFER, D3D11_CPU_ACCESS_WRITE, 0, 0}; dev_->CreateBuffer(&cbd, nullptr, &cb_glow_); }
		if (!clamp_smp_) {
			D3D11_SAMPLER_DESC sd{};
			sd.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
			sd.AddressU = sd.AddressV = sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
			sd.MaxLOD = D3D11_FLOAT32_MAX;
			dev_->CreateSamplerState(&sd, &clamp_smp_);
		}
		if (!cb_glow_ || !clamp_smp_) { glow_note = "could not make its buffer / sampler"; return false; }
		ID3D11DeviceContext1* c1 = nullptr;
		if (FAILED(ctx->QueryInterface(__uuidof(ID3D11DeviceContext1), reinterpret_cast<void**>(&c1)))) return false;
		GlowCB g{};
		const size_t n = std::min<size_t>(S.size(), 8);
		g.info[0] = float(n); g.info[1] = float(cloud_slices_); g.info[2] = mask_pow;
		g.scr[0] = float(W); g.scr[1] = float(H); g.scr[2] = 1.0f / float(W); g.scr[3] = 1.0f / float(H);
		g.expo[0] = expo_ref; g.expo[1] = glow_gain; g.expo[2] = expo_ref > 0 ? 1.0f : 0.0f; g.expo[3] = gain;
		for (int k = 0; k < 4; k++) { g.str[k] = structure[k]; g.camF[k] = cam[k]; g.camR[k] = cam[4 + k]; g.camU[k] = cam[8 + k]; }
		for (size_t i = 0; i < n; i++) {
			g.p[i][0] = S[i].x; g.p[i][1] = S[i].y; g.p[i][2] = S[i].z; g.p[i][3] = S[i].kind;
			g.c[i][0] = S[i].r; g.c[i][1] = S[i].g; g.c[i][2] = S[i].b;
		}
		D3D11_MAPPED_SUBRESOURCE m;
		if (FAILED(ctx->Map(cb_glow_, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) { c1->Release(); return false; }
		std::memcpy(m.pData, &g, sizeof g);
		ctx->Unmap(cb_glow_, 0);
		ID3DDeviceContextState* prev = nullptr;
		c1->SwapDeviceContextState(state_, &prev);
		const D3D11_VIEWPORT vp{0, 0, float(W), float(H), 0, 1};
		ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
		ctx->IASetInputLayout(nullptr);
		ctx->VSSetShader(vs_, nullptr, 0);
		// the cloud's shape: the scene as it is before us, down its mip chain (shared with the scene light, which then
		// takes it again after this pass - our smoke is lit by the glow too)
		const bool shape = structure[3] > 0 && light_for(ctx, bb);
		if (!shape && structure[3] > 0) {
			g.str[3] = 0;
			if (SUCCEEDED(ctx->Map(cb_glow_, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) { std::memcpy(m.pData, &g, sizeof g); ctx->Unmap(cb_glow_, 0); }
		}
		if (shape) ctx->PSSetShaderResources(12, 1, &light_srv_);
		ctx->PSSetShader(ps_glow_, nullptr, 0);
		ctx->PSSetShaderResources(13, 1, &cloud_srv_);
		ctx->PSSetSamplers(1, 1, &clamp_smp_);
		ctx->PSSetConstantBuffers(4, 1, &cb_glow_);
		ctx->OMSetRenderTargets(1, &bb_rtv_, nullptr);
		const float bf[4] = {0, 0, 0, 0};
		ctx->OMSetBlendState(blend_, bf, 0xffffffff);
		ctx->OMSetDepthStencilState(dss_, 0);
		ctx->RSSetState(rs_);
		ctx->RSSetViewports(1, &vp);
		ctx->Draw(3, 0);
		ID3D11ShaderResourceView* off = nullptr;
		ctx->PSSetShaderResources(13, 1, &off);
		ctx->PSSetShaderResources(12, 1, &off);
		ctx->OMSetRenderTargets(0, nullptr, nullptr);
		c1->SwapDeviceContextState(prev, nullptr);
		if (prev) prev->Release();
		c1->Release();
		glow_note = "drawn, " + std::to_string(n) + " patch(es), cloud shape " + (shape ? "on" : structure[3] > 0 ? "unavailable (" + light_note + ")" : "off");
		return true;
	}

	bool half_ready() const { return ps_upm_ && ps_ups_ && cb_up_; }   // (the half-size upsample compiled)
	std::string depth_path;  // how depth is read, for the status file
	bool depth_written = false;   // last frame wrote our smoke's depth into DCS's scene depth
	double gpu_ms = -1;      // last measured GPU time of our draw (-1 = not yet)

private:
	template <class T> static void rel(T*& p) { if (p) { p->Release(); p = nullptr; } }
	struct Buf { ID3D11Buffer* buf = nullptr; ID3D11ShaderResourceView* srv = nullptr; size_t cap = 0; };

	ID3D11Device* dev_ = nullptr;
	ID3D11VertexShader* vs_ = nullptr;
	ID3D11PixelShader *ps_ms_ = nullptr, *ps_ss_ = nullptr;
	ID3D11Buffer* cb_ = nullptr;
	ID3D11BlendState* blend_ = nullptr;
	ID3D11RasterizerState* rs_ = nullptr;
	ID3D11DepthStencilState* dss_ = nullptr;
	ID3DDeviceContextState* state_ = nullptr;
	ID3D11PixelShader *ps_dms_ = nullptr, *ps_dss_ = nullptr;
	ID3D11DepthStencilState* dss_write_ = nullptr;
	ID3D11Texture2D* aux_tex_ = nullptr;
	ID3D11RenderTargetView* aux_rtv_ = nullptr;
	ID3D11ShaderResourceView* aux_srv_ = nullptr;
	UINT aux_w_ = 0, aux_h_ = 0, aux_n_ = 0;
	ID3D11Resource* dsv_res_ = nullptr;
	ID3D11DepthStencilView* dsv_ = nullptr;
	ID3D11PixelShader* ps_probe_ = nullptr;
	ID3D11PixelShader *ps_upm_ = nullptr, *ps_ups_ = nullptr;   // half size: the upsample into the scene (scene depth MSAA / not)
	ID3D11Buffer* cb_up_ = nullptr;
	ID3D11Texture2D *lo_tex_ = nullptr, *loa_tex_ = nullptr;
	ID3D11RenderTargetView *lo_rtv_ = nullptr, *loa_rtv_ = nullptr;
	ID3D11ShaderResourceView *lo_srv_ = nullptr, *loa_srv_ = nullptr;
	UINT lo_w_ = 0, lo_h_ = 0;
	// the half-size targets: colour + transmittance (16-bit float, as the scene) and our smoke's depth + opacity
	bool lo_for(UINT w, UINT h)
	{
		if (lo_tex_ && loa_tex_ && lo_w_ == w && lo_h_ == h) return true;
		rel(lo_tex_); rel(lo_rtv_); rel(lo_srv_); rel(loa_tex_); rel(loa_rtv_); rel(loa_srv_); lo_w_ = lo_h_ = 0;
		if (!dev_ || w == 0 || h == 0) return false;
		D3D11_TEXTURE2D_DESC t{w, h, 1, 1, DXGI_FORMAT_R16G16B16A16_FLOAT, {1, 0}, D3D11_USAGE_DEFAULT, D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE, 0, 0};
		D3D11_TEXTURE2D_DESC ta = t; ta.Format = DXGI_FORMAT_R32G32_FLOAT;
		if (FAILED(dev_->CreateTexture2D(&t, nullptr, &lo_tex_)) || FAILED(dev_->CreateRenderTargetView(lo_tex_, nullptr, &lo_rtv_)) ||
		    FAILED(dev_->CreateShaderResourceView(lo_tex_, nullptr, &lo_srv_)) || FAILED(dev_->CreateTexture2D(&ta, nullptr, &loa_tex_)) ||
		    FAILED(dev_->CreateRenderTargetView(loa_tex_, nullptr, &loa_rtv_)) || FAILED(dev_->CreateShaderResourceView(loa_tex_, nullptr, &loa_srv_))) {
			rel(lo_tex_); rel(lo_rtv_); rel(lo_srv_); rel(loa_tex_); rel(loa_rtv_); rel(loa_srv_);
			return false;
		}
		lo_w_ = w; lo_h_ = h;
		return true;
	}
	ID3D11RasterizerState* rs_scissor_ = nullptr;
	ID3D11Buffer* cb_probe_ = nullptr;
	ID3D11PixelShader *ps_hgm_ = nullptr, *ps_hgs_ = nullptr, *ps_hput_ = nullptr;
	ID3D11Buffer* cb_heal_ = nullptr;
	ID3D11BlendState* blend_rgb_ = nullptr;
	ID3D11Texture2D* heal_tex_ = nullptr;
	ID3D11RenderTargetView* heal_rtv_ = nullptr;
	ID3D11ShaderResourceView* heal_srv_ = nullptr;
	int heal_w_ = 0, heal_h_ = 0;
	ID3D11Resource *scene_res_ = nullptr, *scene_rtv_res_ = nullptr;
	// the scene light: a copy of the picture with its mip chain (resolved if multisampled), remade on a size / format change
	ID3D11Texture2D* light_tex_ = nullptr;
	ID3D11ShaderResourceView* light_srv_ = nullptr;
	UINT light_w_ = 0, light_h_ = 0; DXGI_FORMAT light_fmt_ = DXGI_FORMAT_UNKNOWN;
	static bool light_fmt_ok(DXGI_FORMAT f) { return f == DXGI_FORMAT_R16G16B16A16_FLOAT || f == DXGI_FORMAT_R11G11B10_FLOAT || f == DXGI_FORMAT_R8G8B8A8_UNORM || f == DXGI_FORMAT_R10G10B10A2_UNORM || f == DXGI_FORMAT_B8G8R8A8_UNORM || f == DXGI_FORMAT_R32G32B32A32_FLOAT; }
	bool light_ok_for(ID3D11Texture2D* bb) const { if (!bb) return false; D3D11_TEXTURE2D_DESC d{}; bb->GetDesc(&d); return light_fmt_ok(d.Format); }
	bool light_for(ID3D11DeviceContext* ctx, ID3D11Texture2D* bb)
	{
		D3D11_TEXTURE2D_DESC d{}; bb->GetDesc(&d);
		light_note = "format " + std::to_string(int(d.Format)) + ", " + std::to_string(d.SampleDesc.Count) + " sample(s), " + std::to_string(d.Width) + "x" + std::to_string(d.Height);
		if (!light_fmt_ok(d.Format)) { light_note += ": no mips for this format - off"; return false; }
		if (!light_tex_ || d.Width != light_w_ || d.Height != light_h_ || d.Format != light_fmt_) {
			if (light_srv_) { light_srv_->Release(); light_srv_ = nullptr; }
			if (light_tex_) { light_tex_->Release(); light_tex_ = nullptr; }
			D3D11_TEXTURE2D_DESC t{};
			t.Width = d.Width; t.Height = d.Height; t.MipLevels = 0; t.ArraySize = 1; t.Format = d.Format; t.SampleDesc.Count = 1;
			t.Usage = D3D11_USAGE_DEFAULT; t.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET; t.MiscFlags = D3D11_RESOURCE_MISC_GENERATE_MIPS;
			if (FAILED(dev_->CreateTexture2D(&t, nullptr, &light_tex_)) || FAILED(dev_->CreateShaderResourceView(light_tex_, nullptr, &light_srv_))) {
				if (light_tex_) { light_tex_->Release(); light_tex_ = nullptr; }
				light_srv_ = nullptr; light_w_ = 0;
				return false;
			}
			light_w_ = d.Width; light_h_ = d.Height; light_fmt_ = d.Format;
		}
		if (d.SampleDesc.Count > 1) ctx->ResolveSubresource(light_tex_, 0, bb, 0, d.Format);
		else ctx->CopySubresourceRegion(light_tex_, 0, 0, 0, 0, bb, 0, nullptr);
		ctx->GenerateMips(light_srv_);
		light_note += ": copied, mips made";
		return true;
	}
	// the night cloud glow: its shader, constants, a clamping sampler and a view of DCS's cloud march (kept per texture)
	struct GlowCB { float info[4], scr[4], expo[4], str[4], camF[4], camR[4], camU[4], p[8][4], c[8][4]; };   // (impacts.hlsl cbuffer Glow, in order)
	ID3D11PixelShader* ps_glow_ = nullptr;
	ID3D11Buffer* cb_glow_ = nullptr;
	ID3D11SamplerState* clamp_smp_ = nullptr;
	ID3D11ShaderResourceView* cloud_srv_ = nullptr;
	ID3D11Resource* cloud_res_ = nullptr;
	UINT cloud_slices_ = 0;
	bool cloud_view(ID3D11Resource* cloud, const LogFn& log)
	{
		if (cloud == cloud_res_) { if (!cloud_srv_) glow_note = "the cloud march is not readable"; return cloud_srv_ != nullptr; }
		rel(cloud_srv_); cloud_slices_ = 0;
		cloud_res_ = cloud;
		ID3D11Texture2D* t = nullptr;
		if (FAILED(cloud->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&t)))) { glow_note = "the cloud march is not a 2-D texture"; return false; }
		D3D11_TEXTURE2D_DESC d;
		t->GetDesc(&d);
		DXGI_FORMAT f = DXGI_FORMAT_UNKNOWN;   // (only formats with an alpha channel: alpha = the cloud's opacity)
		switch (d.Format) {
		case DXGI_FORMAT_R16G16B16A16_TYPELESS: case DXGI_FORMAT_R16G16B16A16_FLOAT: f = DXGI_FORMAT_R16G16B16A16_FLOAT; break;
		case DXGI_FORMAT_R32G32B32A32_TYPELESS: case DXGI_FORMAT_R32G32B32A32_FLOAT: f = DXGI_FORMAT_R32G32B32A32_FLOAT; break;
		default: break;
		}
		char m[200];
		if (f == DXGI_FORMAT_UNKNOWN || d.SampleDesc.Count != 1 || !(d.BindFlags & D3D11_BIND_SHADER_RESOURCE)) {
			std::snprintf(m, sizeof m, "night cloud glow: DCS's cloud march is not readable (fmt %d, %u samples, bind flags %u) - no glow", int(d.Format), d.SampleDesc.Count, d.BindFlags);
			log(m); glow_note = m; t->Release();
			return false;
		}
		D3D11_SHADER_RESOURCE_VIEW_DESC sv{};
		sv.Format = f;
		sv.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2DARRAY;
		sv.Texture2DArray.MostDetailedMip = 0; sv.Texture2DArray.MipLevels = 1;
		sv.Texture2DArray.FirstArraySlice = 0; sv.Texture2DArray.ArraySize = d.ArraySize;
		if (FAILED(dev_->CreateShaderResourceView(t, &sv, &cloud_srv_))) cloud_srv_ = nullptr;
		cloud_slices_ = std::min<UINT>(d.ArraySize, 4);
		std::snprintf(m, sizeof m, "night cloud glow: reading DCS's cloud march (%ux%ux%u fmt %d)%s", d.Width, d.Height, d.ArraySize, int(d.Format), cloud_srv_ ? "" : " - view FAILED");
		log(m);
		t->Release();
		return cloud_srv_ != nullptr;
	}
	ID3D11ShaderResourceView* scene_srv_ = nullptr;
	ID3D11RenderTargetView* scene_rtv_ = nullptr;
	bool heal_for(int w, int h)
	{
		if (heal_tex_ && heal_w_ >= w && heal_h_ == h) return true;
		rel(heal_tex_); rel(heal_rtv_); rel(heal_srv_);
		const int ww = std::max(w, 16 * h);
		D3D11_TEXTURE2D_DESC t{UINT(ww), UINT(h), 1, 1, DXGI_FORMAT_R16G16B16A16_FLOAT, {1, 0}, D3D11_USAGE_DEFAULT,
		                       D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE, 0, 0};
		if (FAILED(dev_->CreateTexture2D(&t, nullptr, &heal_tex_)) || FAILED(dev_->CreateRenderTargetView(heal_tex_, nullptr, &heal_rtv_)) ||
		    FAILED(dev_->CreateShaderResourceView(heal_tex_, nullptr, &heal_srv_))) { rel(heal_tex_); rel(heal_rtv_); rel(heal_srv_); heal_w_ = 0; return false; }
		heal_w_ = ww; heal_h_ = h;
		return true;
	}
	// a shader view and a target view of DCS's HDR scene (16-bit float, typeless views get the float format)
	bool scene_views(ID3D11Texture2D* scene, const LogFn& log)
	{
		D3D11_TEXTURE2D_DESC d;
		scene->GetDesc(&d);
		const DXGI_FORMAT f = d.Format == DXGI_FORMAT_R16G16B16A16_TYPELESS ? DXGI_FORMAT_R16G16B16A16_FLOAT : d.Format;
		if (scene != scene_res_) {
			rel(scene_srv_);
			scene_res_ = scene;
			D3D11_SHADER_RESOURCE_VIEW_DESC sv{};
			sv.Format = f;
			sv.ViewDimension = d.SampleDesc.Count > 1 ? D3D11_SRV_DIMENSION_TEXTURE2DMS : D3D11_SRV_DIMENSION_TEXTURE2D;
			if (d.SampleDesc.Count == 1) sv.Texture2D.MipLevels = 1;
			if (!(d.BindFlags & D3D11_BIND_SHADER_RESOURCE) || FAILED(dev_->CreateShaderResourceView(scene, &sv, &scene_srv_))) {
				scene_srv_ = nullptr;
				log("cloud occlusion: DCS's HDR scene is not readable by shaders - probe holes are not refilled");
			}
		}
		if (scene != scene_rtv_res_) {
			rel(scene_rtv_);
			scene_rtv_res_ = scene;
			D3D11_RENDER_TARGET_VIEW_DESC rv{};
			rv.Format = f;
			rv.ViewDimension = d.SampleDesc.Count > 1 ? D3D11_RTV_DIMENSION_TEXTURE2DMS : D3D11_RTV_DIMENSION_TEXTURE2D;
			if (FAILED(dev_->CreateRenderTargetView(scene, &rv, &scene_rtv_))) scene_rtv_ = nullptr;
		}
		return scene_srv_ && scene_rtv_;
	}
	// the extra target for the depth pass: R32G32 float, the picture's size and sample count (= the scene depth's)
	bool aux_for(ID3D11Texture2D* bb, bool depth_ms)
	{
		D3D11_TEXTURE2D_DESC d;
		bb->GetDesc(&d);
		if ((d.SampleDesc.Count > 1) != depth_ms) return false;   // the picture and the scene depth must match
		if (aux_tex_ && aux_w_ == d.Width && aux_h_ == d.Height && aux_n_ == d.SampleDesc.Count) return true;
		rel(aux_tex_); rel(aux_rtv_); rel(aux_srv_);
		D3D11_TEXTURE2D_DESC t{d.Width, d.Height, 1, 1, DXGI_FORMAT_R32G32_FLOAT, {d.SampleDesc.Count, 0}, D3D11_USAGE_DEFAULT,
		                       D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE, 0, 0};
		if (FAILED(dev_->CreateTexture2D(&t, nullptr, &aux_tex_)) || FAILED(dev_->CreateRenderTargetView(aux_tex_, nullptr, &aux_rtv_)) ||
		    FAILED(dev_->CreateShaderResourceView(aux_tex_, nullptr, &aux_srv_))) { rel(aux_tex_); rel(aux_rtv_); rel(aux_srv_); return false; }
		aux_w_ = d.Width; aux_h_ = d.Height; aux_n_ = d.SampleDesc.Count;
		return true;
	}
	// a writable view of DCS's scene depth (typeless formats get their depth-stencil format)
	bool dsv_for(ID3D11Resource* depth)
	{
		if (depth == dsv_res_) return dsv_ != nullptr;
		rel(dsv_);
		dsv_res_ = depth;
		ID3D11Texture2D* t = nullptr;
		if (FAILED(depth->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&t)))) return false;
		D3D11_TEXTURE2D_DESC d;
		t->GetDesc(&d);
		DXGI_FORMAT f = DXGI_FORMAT_UNKNOWN;
		switch (d.Format) {
		case DXGI_FORMAT_R32G8X24_TYPELESS: case DXGI_FORMAT_D32_FLOAT_S8X24_UINT: f = DXGI_FORMAT_D32_FLOAT_S8X24_UINT; break;
		case DXGI_FORMAT_R24G8_TYPELESS: case DXGI_FORMAT_D24_UNORM_S8_UINT: f = DXGI_FORMAT_D24_UNORM_S8_UINT; break;
		case DXGI_FORMAT_R32_TYPELESS: case DXGI_FORMAT_D32_FLOAT: f = DXGI_FORMAT_D32_FLOAT; break;
		default: break;
		}
		if (f != DXGI_FORMAT_UNKNOWN && (d.BindFlags & D3D11_BIND_DEPTH_STENCIL)) {
			D3D11_DEPTH_STENCIL_VIEW_DESC v{};
			v.Format = f;
			v.ViewDimension = d.SampleDesc.Count > 1 ? D3D11_DSV_DIMENSION_TEXTURE2DMS : D3D11_DSV_DIMENSION_TEXTURE2D;
			dev_->CreateDepthStencilView(t, &v, &dsv_);
		}
		t->Release();
		return dsv_ != nullptr;
	}
	ID3D11Texture3D* noise_tex_ = nullptr;
	ID3D11ShaderResourceView* noise_srv_ = nullptr;
	ID3D11SamplerState* noise_smp_ = nullptr;
	Buf bufs_[4];
	ID3D11Resource* depth_res_ = nullptr;
	ID3D11ShaderResourceView* depth_srv_ = nullptr;
	bool depth_ms_ = false;
	ID3D11Texture2D* bb_tex_ = nullptr;
	ID3D11RenderTargetView* bb_rtv_ = nullptr;
	FILETIME shader_time_{};
	struct Q { ID3D11Query *disj = nullptr, *a = nullptr, *b = nullptr; bool pending = false; };
	Q q_[4];
	int q_i_ = 0;

	// GPU time of our draw via timestamp queries, read back 3 frames later without stalling
	void q_begin(ID3D11DeviceContext* ctx)
	{
		for (auto& q : q_) {
			if (!q.pending) continue;
			D3D11_QUERY_DATA_TIMESTAMP_DISJOINT dj;
			UINT64 ta, tb;
			if (ctx->GetData(q.disj, &dj, sizeof dj, D3D11_ASYNC_GETDATA_DONOTFLUSH) == S_OK &&
			    ctx->GetData(q.a, &ta, sizeof ta, D3D11_ASYNC_GETDATA_DONOTFLUSH) == S_OK &&
			    ctx->GetData(q.b, &tb, sizeof tb, D3D11_ASYNC_GETDATA_DONOTFLUSH) == S_OK) {
				if (!dj.Disjoint && dj.Frequency) gpu_ms = 1000.0 * double(tb - ta) / double(dj.Frequency);
				q.pending = false;
			}
		}
		Q& q = q_[q_i_];
		if (q.pending) return;
		if (!q.disj) {
			D3D11_QUERY_DESC dd{D3D11_QUERY_TIMESTAMP_DISJOINT, 0}, td{D3D11_QUERY_TIMESTAMP, 0};
			dev_->CreateQuery(&dd, &q.disj); dev_->CreateQuery(&td, &q.a); dev_->CreateQuery(&td, &q.b);
		}
		if (q.disj && q.a && q.b) { ctx->Begin(q.disj); ctx->End(q.a); }
	}
	void q_end(ID3D11DeviceContext* ctx)
	{
		Q& q = q_[q_i_];
		if (!q.pending && q.disj && q.a && q.b) { ctx->End(q.b); ctx->End(q.disj); q.pending = true; }
		q_i_ = (q_i_ + 1) % 4;
	}

	void compile(const std::wstring& path, const LogFn& log)
	{
		HMODULE dc = LoadLibraryW(L"d3dcompiler_47.dll");
		auto compile_fn = dc ? reinterpret_cast<pD3DCompile>(reinterpret_cast<void*>(GetProcAddress(dc, "D3DCompile"))) : nullptr;
		if (!compile_fn) { log("impacts: D3DCompile unavailable"); return; }
		FILE* f = _wfopen(path.c_str(), L"rb");
		if (!f) { log("impacts: shader file not found"); return; }
		std::string src;
		char buf[4096];
		size_t n;
		while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) src.append(buf, n);
		std::fclose(f);
		auto one = [&](const char* entry, const char* target, bool ms, ID3DBlob** out) {
			const D3D_SHADER_MACRO defs[] = {{"DEPTH_MS", "1"}, {nullptr, nullptr}};
			ID3DBlob* err = nullptr;
			HRESULT hr = compile_fn(src.data(), src.size(), "impacts.hlsl", ms ? defs : nullptr, nullptr, entry, target,
			                        D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, out, &err);
			if (FAILED(hr)) {
				std::string m = "impacts: shader compile FAILED (keeping the previous shader): ";
				if (err) m.append(static_cast<const char*>(err->GetBufferPointer()), std::min<size_t>(err->GetBufferSize(), 600));
				log(m.c_str());
			}
			if (err) err->Release();
			return SUCCEEDED(hr);
		};
		ID3DBlob *bv = nullptr, *bm = nullptr, *bs = nullptr, *bdm = nullptr, *bds = nullptr;
		if (one("ps_depth", "ps_5_0", true, &bdm) && one("ps_depth", "ps_5_0", false, &bds)) {
			ID3D11PixelShader *a = nullptr, *b = nullptr;
			if (SUCCEEDED(dev_->CreatePixelShader(bdm->GetBufferPointer(), bdm->GetBufferSize(), nullptr, &a)) &&
			    SUCCEEDED(dev_->CreatePixelShader(bds->GetBufferPointer(), bds->GetBufferSize(), nullptr, &b))) {
				rel(ps_dms_); rel(ps_dss_); ps_dms_ = a; ps_dss_ = b;
			} else { rel(a); rel(b); }
		}
		rel(bdm); rel(bds);
		ID3DBlob *bhm = nullptr, *bhs = nullptr, *bhp = nullptr;
		if (one("ps_heal_gather", "ps_5_0", true, &bhm) && one("ps_heal_gather", "ps_5_0", false, &bhs) && one("ps_heal_put", "ps_5_0", false, &bhp)) {
			ID3D11PixelShader *a = nullptr, *b = nullptr, *c = nullptr;
			if (SUCCEEDED(dev_->CreatePixelShader(bhm->GetBufferPointer(), bhm->GetBufferSize(), nullptr, &a)) &&
			    SUCCEEDED(dev_->CreatePixelShader(bhs->GetBufferPointer(), bhs->GetBufferSize(), nullptr, &b)) &&
			    SUCCEEDED(dev_->CreatePixelShader(bhp->GetBufferPointer(), bhp->GetBufferSize(), nullptr, &c))) {
				rel(ps_hgm_); rel(ps_hgs_); rel(ps_hput_); ps_hgm_ = a; ps_hgs_ = b; ps_hput_ = c;
			} else { rel(a); rel(b); rel(c); }
		}
		rel(bhm); rel(bhs); rel(bhp);
		ID3DBlob *bum = nullptr, *bus = nullptr;
		if (one("ps_up", "ps_5_0", true, &bum) && one("ps_up", "ps_5_0", false, &bus)) {
			ID3D11PixelShader *a = nullptr, *b = nullptr;
			if (SUCCEEDED(dev_->CreatePixelShader(bum->GetBufferPointer(), bum->GetBufferSize(), nullptr, &a)) &&
			    SUCCEEDED(dev_->CreatePixelShader(bus->GetBufferPointer(), bus->GetBufferSize(), nullptr, &b))) {
				rel(ps_upm_); rel(ps_ups_); ps_upm_ = a; ps_ups_ = b;
			} else { rel(a); rel(b); }
		}
		rel(bum); rel(bus);
		if (!cb_up_) { D3D11_BUFFER_DESC cbd{16, D3D11_USAGE_DYNAMIC, D3D11_BIND_CONSTANT_BUFFER, D3D11_CPU_ACCESS_WRITE, 0, 0}; dev_->CreateBuffer(&cbd, nullptr, &cb_up_); }
		ID3DBlob* bg = nullptr;
		if (one("ps_cloud_glow", "ps_5_0", false, &bg)) {   // (on its own: a failure leaves the rest running, without the glow)
			ID3D11PixelShader* a = nullptr;
			if (SUCCEEDED(dev_->CreatePixelShader(bg->GetBufferPointer(), bg->GetBufferSize(), nullptr, &a))) { rel(ps_glow_); ps_glow_ = a; }
		}
		rel(bg);
		ID3DBlob* bp = nullptr;
		if (one("ps_probe", "ps_5_0", false, &bp)) {
			ID3D11PixelShader* a = nullptr;
			if (SUCCEEDED(dev_->CreatePixelShader(bp->GetBufferPointer(), bp->GetBufferSize(), nullptr, &a))) { rel(ps_probe_); ps_probe_ = a; }
		}
		rel(bp);
		if (one("vs_main", "vs_5_0", false, &bv) && one("ps_main", "ps_5_0", true, &bm) && one("ps_main", "ps_5_0", false, &bs)) {
			ID3D11VertexShader* v = nullptr;
			ID3D11PixelShader *pm = nullptr, *pss = nullptr;
			if (SUCCEEDED(dev_->CreateVertexShader(bv->GetBufferPointer(), bv->GetBufferSize(), nullptr, &v)) &&
			    SUCCEEDED(dev_->CreatePixelShader(bm->GetBufferPointer(), bm->GetBufferSize(), nullptr, &pm)) &&
			    SUCCEEDED(dev_->CreatePixelShader(bs->GetBufferPointer(), bs->GetBufferSize(), nullptr, &pss))) {
				rel(vs_); rel(ps_ms_); rel(ps_ss_);
				vs_ = v; ps_ms_ = pm; ps_ss_ = pss;
				log("impacts: shader compiled");
			} else {
				rel(v); rel(pm); rel(pss);
				log("impacts: shader object creation failed (keeping the previous shader)");
			}
		}
		rel(bv); rel(bm); rel(bs);
	}

	bool upload(ID3D11DeviceContext* ctx, int i, const void* data, size_t count, size_t stride)
	{
		Buf& b = bufs_[i];
		size_t need = std::max<size_t>(count, 1);
		if (need > b.cap) {
			rel(b.buf); rel(b.srv);
			size_t cap = std::max<size_t>(64, b.cap);
			while (cap < need) cap *= 2;
			D3D11_BUFFER_DESC bd{UINT(cap * stride), D3D11_USAGE_DYNAMIC, D3D11_BIND_SHADER_RESOURCE, D3D11_CPU_ACCESS_WRITE,
			                     D3D11_RESOURCE_MISC_BUFFER_STRUCTURED, UINT(stride)};
			if (FAILED(dev_->CreateBuffer(&bd, nullptr, &b.buf))) return false;
			D3D11_SHADER_RESOURCE_VIEW_DESC sd{};
			sd.Format = DXGI_FORMAT_UNKNOWN; sd.ViewDimension = D3D11_SRV_DIMENSION_BUFFER; sd.Buffer.NumElements = UINT(cap);
			if (FAILED(dev_->CreateShaderResourceView(b.buf, &sd, &b.srv))) { rel(b.buf); return false; }
			b.cap = cap;
		}
		if (count == 0) return true;
		D3D11_MAPPED_SUBRESOURCE m;
		if (FAILED(ctx->Map(b.buf, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) return false;
		std::memcpy(m.pData, data, count * stride);
		ctx->Unmap(b.buf, 0);
		return true;
	}

	bool rtv_for(ID3D11Texture2D* bb)
	{
		if (bb == bb_tex_ && bb_rtv_) return true;
		rel(bb_rtv_);
		bb_tex_ = bb;
		return SUCCEEDED(dev_->CreateRenderTargetView(bb, nullptr, &bb_rtv_));
	}

	static DXGI_FORMAT srv_format(DXGI_FORMAT f)
	{
		switch (f) {
		case DXGI_FORMAT_R32G8X24_TYPELESS: case DXGI_FORMAT_D32_FLOAT_S8X24_UINT: return DXGI_FORMAT_R32_FLOAT_X8X24_TYPELESS;
		case DXGI_FORMAT_R24G8_TYPELESS: case DXGI_FORMAT_D24_UNORM_S8_UINT: return DXGI_FORMAT_R24_UNORM_X8_TYPELESS;
		case DXGI_FORMAT_R32_TYPELESS: case DXGI_FORMAT_D32_FLOAT: return DXGI_FORMAT_R32_FLOAT;
		case DXGI_FORMAT_R16_TYPELESS: case DXGI_FORMAT_D16_UNORM: return DXGI_FORMAT_R16_UNORM;
		default: return DXGI_FORMAT_UNKNOWN;
		}
	}

	// SRV straight on DCS's depth when it allows shader reads (no copy); otherwise none (drawn without occlusion)
	ID3D11ShaderResourceView* depth_view(ID3D11Resource* depth, bool& ms, const LogFn& log)
	{
		ms = depth_ms_;
		if (!depth) { depth_path = "none"; return nullptr; }
		if (depth == depth_res_) return depth_srv_;   // decided once per depth buffer (null = not readable)
		rel(depth_srv_);
		depth_res_ = depth;
		ID3D11Texture2D* t = nullptr;
		if (FAILED(depth->QueryInterface(__uuidof(ID3D11Texture2D), reinterpret_cast<void**>(&t)))) return nullptr;
		D3D11_TEXTURE2D_DESC d;
		t->GetDesc(&d);
		DXGI_FORMAT vf = srv_format(d.Format);
		if ((d.BindFlags & D3D11_BIND_SHADER_RESOURCE) && vf != DXGI_FORMAT_UNKNOWN) {
			D3D11_SHADER_RESOURCE_VIEW_DESC sd{};
			sd.Format = vf;
			depth_ms_ = d.SampleDesc.Count > 1;
			sd.ViewDimension = depth_ms_ ? D3D11_SRV_DIMENSION_TEXTURE2DMS : D3D11_SRV_DIMENSION_TEXTURE2D;
			if (!depth_ms_) sd.Texture2D.MipLevels = 1;
			if (SUCCEEDED(dev_->CreateShaderResourceView(t, &sd, &depth_srv_))) {
				char m[160];
				std::snprintf(m, sizeof m, "impacts: reading DCS depth directly (%ux%u fmt %d, %u samples)", d.Width, d.Height, int(d.Format), d.SampleDesc.Count);
				log(m);
				depth_path = depth_ms_ ? "direct MSAA" : "direct";
			}
		} else {
			char m[160];
			std::snprintf(m, sizeof m, "impacts: DCS depth not readable by shaders (bind flags %u, fmt %d) - drawing without occlusion", d.BindFlags, int(d.Format));
			log(m);
			depth_path = "unavailable";
		}
		t->Release();
		ms = depth_ms_;
		return depth_srv_;
	}
};

} // namespace mfx
